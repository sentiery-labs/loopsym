"""Generate C++14 from trusted Loopsym APE-DSC three-axis diagrams.

The PX4 adapter and the standalone closed loop call the same generated
derivatives. Only the host executable contains the simulated plant.
"""

import argparse
import ast
import hashlib
import io
import math
from pathlib import Path
import tarfile
from textwrap import dedent

from .blocks import Constant, Gain, Integrator, PyFunction, Saturation, Scope, Step, Subsystem, Sum
from .core import Port
from .icaect import AXES
from .sim import Simulator, simulation_settings
from .viz import load_json
from .webapi import _scope_paths

FIELDS = {"Virtual input v": "v", "Error integral": "ei", "Sign integral": "z",
          "Rate estimate": "q_hat", "Xi estimate": "xi", "Gamma": "gamma"}
INPUTS = {"angle": "angle", "rate": "rate", "accel": "accel", "g+hU": "nominal"}
OPS = {ast.Add: "+", ast.Sub: "-", ast.Mult: "*", ast.Div: "/", ast.Gt: ">", ast.Lt: "<"}


def number(v):
    if type(v) not in (float, int) or not math.isfinite(v):
        raise ValueError("Expected finite scalar")
    return f"T({float(v)!r})"


def expression(node, names):
    if isinstance(node, ast.Name) and node.id in names:
        return names[node.id]
    if isinstance(node, ast.Constant):
        return number(node.value)
    if isinstance(node, ast.UnaryOp) and isinstance(node.op, ast.USub):
        return "(-" + expression(node.operand, names) + ")"
    if isinstance(node, ast.BinOp) and type(node.op) in OPS:
        return f"({expression(node.left, names)} {OPS[type(node.op)]} {expression(node.right, names)})"
    if isinstance(node, ast.Compare) and len(node.ops) == 1 and type(node.ops[0]) in OPS:
        return f"T({expression(node.left, names)} {OPS[type(node.ops[0])]} {expression(node.comparators[0], names)})"
    if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and not node.keywords:
        fn = node.func.id
        args = [expression(n, names) for n in node.args]
        if fn in ("cos", "sqrt", "abs") and len(args) == 1:
            return f"std::{fn}({args[0]})"
        if fn in ("min", "max") and len(args) >= 2:
            value = args[0]
            for arg in args[1:]:
                value = f"std::f{fn}({value}, {arg})"
            return value
    raise ValueError(f"Unsupported code generation expression: {ast.dump(node)}")


def function(block, args, prefix, lines, host):
    """Lower scalar expressions and straight-line def bodies to typed temporaries."""
    body = ast.parse(dedent(block.expr)).body
    env = {"pi": number(math.pi)}
    if host:
        env["t"] = "t"
    if len(body) == 1 and isinstance(body[0], ast.Expr):
        env.update({f"u{i}": value for i, value in enumerate(args)})
        return [expression(body[0].value, env)]
    if len(body) != 1 or not isinstance(body[0], ast.FunctionDef):
        raise ValueError("Expected one scalar function")
    fn = body[0]
    if fn.decorator_list or fn.args.defaults or fn.args.vararg or fn.args.kwarg or fn.args.kwonlyargs:
        raise ValueError("Unsupported function signature")
    params = [a.arg for a in fn.args.args]
    if params[:1] == ["t"] and host:
        params.pop(0)
    env.update(zip(params, args, strict=True))
    for i, stmt in enumerate(fn.body[:-1]):
        if not (isinstance(stmt, ast.Assign) and len(stmt.targets) == 1 and isinstance(stmt.targets[0], ast.Name)):
            raise ValueError("Only scalar assignments before return are supported")
        name = f"{prefix}a{i}"
        lines.append(f"const T {name} = {expression(stmt.value, env)};")
        env[stmt.targets[0].id] = name
    if not isinstance(fn.body[-1], ast.Return):
        raise ValueError("Expected return")
    out = fn.body[-1].value
    return [expression(v, env) for v in (out.elts if isinstance(out, ast.Tuple) else [out])]


def emit(sim, blocks, signals, dt=None, pilot=None):
    lines = []
    for i, b in enumerate(b for b in sim.order if b in blocks):
        if isinstance(b, (Scope, Integrator)):
            continue
        args = [signals[sim.bd.wires[Port(b, j)]] for j in range(b.n_in)]
        prefix = f"b{i}_"
        if pilot and b in pilot:
            i = pilot.index(b)
            rhs = [f"T(pilot.command({i})) * T(pilot.gain({i})) / {args[2]}"]
        elif isinstance(b, Constant):
            rhs = [number(b.value)]
        elif isinstance(b, Gain):
            rhs = [f"{number(b.k)} * {args[0]}"]
        elif isinstance(b, Sum):
            rhs = [" ".join(f"{s} {a}" for s, a in zip(b.signs, args, strict=True))]
        elif isinstance(b, Saturation):
            rhs = [f"std::fmin(std::fmax({args[0]}, {number(b.lo)}), {number(b.hi)})"]
        elif isinstance(b, PyFunction) and b.expr:
            rhs = function(b, args, prefix, lines, dt is not None)
        elif isinstance(b, Step) and dt is not None:
            k = round(b.t_on / dt)
            if not math.isclose(k * dt, b.t_on, rel_tol=4e-16):
                raise ValueError("Only grid-aligned Step times are supported")
            rhs = [f"step >= {k} ? {number(b.height)} : T(0)"]
        else:
            raise ValueError(f"Unsupported block {b.name!r} ({type(b).__name__})")
        if len(rhs) != b.n_out:
            raise ValueError(f"Output count mismatch on {b.name}")
        for j, formula in enumerate(rhs):
            if formula.isidentifier():
                signals[Port(b, j)] = formula
                continue
            var = prefix + str(j)
            lines.append(f"const T {var} = {formula};")
            signals[Port(b, j)] = var
    return lines


def named(d, name):
    b, = [block for block in d.blocks if block.name == name and isinstance(block, Subsystem)]
    return b.inner


def leaves(d):
    for b in d.blocks:
        if isinstance(b, Subsystem):
            yield from leaves(b.inner)
        else:
            yield b


def partition(sim, axis):
    d = named(sim.model, axis)
    plant = named(d, "Dynamics")
    group = set(leaves(named(d, "Controller"))) | set(leaves(named(d, "APE")))
    states = {b.name: b for b in group if isinstance(b, Integrator)}
    if (set(states) != set(FIELDS) or sum(isinstance(b, Integrator) for b in group) != len(FIELDS)
            or any(b.x0 != 0 for b in states.values())):
        raise ValueError(f"{axis} requires the six APE-DSC states initialized to zero")
    external = [plant.wires[Port(next(b for b in plant.blocks if b.name == name), 0)] for name in INPUTS]
    local = dict(zip(external, INPUTS.values(), strict=True))
    ordered = [states[k] for k in FIELDS]
    for b in ordered:
        local[Port(b, 0)] = "x." + FIELDS[b.name]
    lines = emit(sim, group, local)
    deriv = ", ".join(local[sim.bd.wires[Port(b, 0)]] for b in ordered)
    lines.append("return {" + deriv + "};")
    code = "\n".join("    " + line for line in lines)
    return group, ordered, external, f"""
template<typename T>
inline State<T> {axis.lower()}(const State<T> &x, T angle, T rate, T accel, T nominal)
{{
{code}
}}
"""


def generate(diagram, *, bench=False):
    """Return the embedded controller header and its standalone host plant."""
    settings = simulation_settings(diagram)
    dt = settings["dt"]
    sim = Simulator(diagram)
    if any(b.state_size and not isinstance(b, Integrator) for b in sim.bd.blocks):
        raise ValueError("Only scalar Integrator states supported")
    groups = {axis: partition(sim, axis) for axis in AXES}
    header = """// Generated by loopsym.ape_codegen. Edit the source diagram and regenerate.
#pragma once
#include <cmath>

namespace loopsym {
namespace generated {
template<typename T> struct State { T v, ei, z, q_hat, xi, gamma; };
""" + "".join(g[-1] for g in groups.values()) + "} // generated\n} // loopsym\n"
    other = set(sim.bd.blocks).difference(*(g[0] for g in groups.values()))
    states = [b for b in sim.bd.blocks if isinstance(b, Integrator)]
    signals = {Port(b, 0): f"x[{sim.offsets[b]}]" for b in states}
    pilot = None
    lines = []
    if bench:
        plants = [named(named(diagram, axis), "Dynamics") for axis in AXES]
        pilot = [next(b for b in p.blocks if b.name == "Physical input") for p in plants]
        # Pass measured states and the pitch drift at the control sample.
        angles, rates = [[signals[g[2][j]] for g in groups.values()] for j in (0, 1)]
        inertia = [next(b.value for b in diagram.blocks if b.name == key)
                   for key in ("Ixx", "Iyy", "Izz")]
        factor = (inertia[2] - inertia[0]) / inertia[1]
        drift = f"{factor!r} * {rates[0]} * {rates[2]}"
        lines.append("if (record && step % pilot.stride == 0) { pilot.update(" +
                     ", ".join(angles + rates + [drift]) + "); }")
    lines.extend(emit(sim, other, signals, dt, pilot))
    for b in states:
        if b in other:
            lines.append(f"dx[{sim.offsets[b]}] = {signals[sim.bd.wires[Port(b, 0)]]};")
    if bench:
        realized = [signals[g[2][3]] + " - " + signals[sim.bd.wires[Port(b, 1)]]
                    for b, g in zip(pilot, groups.values(), strict=True)]
        lines.append("if (record) { pilot.allocated(" + ", ".join(realized) + "); }")
    for axis, (_, ordered, external, _) in (() if bench else groups.items()):
        init = ", ".join(signals[Port(b, 0)] for b in ordered)
        args = ", ".join(signals[src] for src in external)
        lines.append(f"const auto d{axis} = loopsym::generated::{axis.lower()}<T>({{{init}}}, {args});")
        for b in ordered:
            lines.append(f"dx[{sim.offsets[b]}] = d{axis}.{FIELDS[b.name]};")
    outputs = {}
    for path, scope in _scope_paths(diagram):
        for j, label in enumerate(scope.labels):
            if label == "angle_deg":
                label = path.split("/")[0].lower() + "_deg"
            elif not path.startswith("Motors/"):
                continue
            if not label.isascii() or not label.isidentifier() or label in outputs:
                raise ValueError("Unsupported output label")
            outputs[label] = signals[sim.bd.wires[Port(scope, j)]]
    if not all(axis.lower() + "_deg" in outputs for axis in AXES):
        raise ValueError("Missing angle scopes")
    lines += ["if (record) {", "    std::cout << step * dt" +
              "".join(" << ',' << " + s for s in outputs.values()) + ";"]
    if bench:
        lines.append("    pilot.record();")
    lines += [r"    std::cout << '\n';", "}"]
    program = HOST.replace("@N@", str(len(states))).replace("@DT@", repr(dt))
    program = program.replace("@STEPS@", str(round(settings["t_end"]/dt)))
    program = program.replace("@INITIAL@", ", ".join(number(b.x0) for b in states))
    program = program.replace("@LABELS@", ",".join(outputs) +
                              (",pid,candidate,sent,active" if bench else ""))
    program = program.replace("@PILOT@", '#include "HostPilot.hpp"\nHostPilot pilot;' if bench
                              else '#include "GeneratedApe.hpp"')
    program = program.replace("@MAIN@", BENCH_MAIN if bench else DEFAULT_MAIN)
    return header, program.replace("@BODY@", "\n".join("    " + s for s in lines))


HOST = r"""// Standalone validation only. This translation unit does not enter PX4.
#include <array>
#include <iomanip>
#include <iostream>
#include <string>
@PILOT@

constexpr double dt = @DT@;
template<typename T> using Vector = std::array<T, @N@>;

template<typename T>
Vector<T> eval(int step, T t, const Vector<T> &x, bool record)
{
    Vector<T> dx{};
@BODY@
    return dx;
}

template<typename T>
Vector<T> shift(Vector<T> x, const Vector<T> &k, T h)
{
    for (unsigned i=0; i<x.size(); ++i) { x[i] += h*k[i]; }
    return x;
}

template<typename T> int simulate()
{
    Vector<T> x{{@INITIAL@}};
    std::cout << std::setprecision(17) << "time_s,@LABELS@\n";
    const T h = T(dt);
    for (int n=0; n<=@STEPS@; ++n) {
        const T t = T(n*dt);
        for (T v : x) { if (!std::isfinite(v)) { return 2; } }
        const auto a = eval(n, t, x, true);
        if (n == @STEPS@) { break; }
        // Keep Step gates at the left limit, even for the k4 evaluation.
        const auto b = eval(n, t+h/2, shift(x,a,h/2), false);
        const auto c = eval(n, t+h/2, shift(x,b,h/2), false);
        const auto d = eval(n, t+h, shift(x,c,h), false);
        for (unsigned i=0; i<x.size(); ++i) {
            x[i] += h/6 * (a[i] + 2*b[i] + 2*c[i] + d[i]);
        }
    }
    return 0;
}

int main(int argc, char **argv)
{
@MAIN@
}
"""

DEFAULT_MAIN = r"""
    if (argc == 1) { return simulate<double>(); }
    if (argc == 2 && std::string(argv[1]) == "float") { return simulate<float>(); }
    return 1;
"""

BENCH_MAIN = r"""
    if (argc != 3) { return 1; }
    const std::string mode(argv[1]);
    if (mode != "pid" && mode != "pitch") { return 1; }
    if (std::string(argv[2]) != "1" && std::string(argv[2]) != "4") { return 1; }
    pilot.configure(mode == "pitch", std::stoi(argv[2]), dt);
    return simulate<double>();
"""


def export(model, dest):
    header, program = generate(load_json(model))
    dest.mkdir(parents=True, exist_ok=False)
    (dest / "GeneratedApe.hpp").write_text(header, encoding="utf-8", newline="\n")
    (dest / "closed_loop.cpp").write_text(program, encoding="utf-8", newline="\n")
    return hashlib.sha256(header.encode()).hexdigest()


def sitl_package(dest, adapter):
    """Package the freshly generated header with the isolated SITL overlay."""
    files = ["ApeAdapter.hpp", "ApePitch.hpp", "prepare.py", "run.sh", "smoke.py", "flight.py", "contact.py",
             "verify_switch.py", "qgc-ape-switch.patch", "test_pitch.cpp", "README.md", "GeneratedApe.hpp"]
    with tarfile.open(dest / "ape-sitl.tar.gz", "x:gz") as archive:
        for name in files:
            source = (dest if name == "GeneratedApe.hpp" else adapter) / name
            payload = source.read_bytes().replace(b"\r\n", b"\n")
            entry = tarfile.TarInfo("ape-sitl/" + name)
            entry.mode = 0o755 if name == "run.sh" else 0o644
            entry.size = len(payload)
            archive.addfile(entry, io.BytesIO(payload))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("model", type=Path, help="Trusted three-axis Loopsym model JSON")
    p.add_argument("dest", type=Path, help="New output directory")
    p.add_argument("--sitl", type=Path, metavar="ADAPTER", help="Package with the px4/ape_sitl directory")
    a = p.parse_args()
    print(export(a.model, a.dest))
    if a.sitl:
        sitl_package(a.dest, a.sitl)


if __name__ == "__main__":
    main()
