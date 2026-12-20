// 뷰어의 실제 저장/열기 핸들러를 실행한다. 파일, 입력 요소만 메모리로 대체한다.
import {readFileSync} from "node:fs";
import assert from "node:assert/strict";
import vm from "node:vm";

const src = readFileSync(new URL("../loopsym/viewer.html", import.meta.url), "utf8");
const script = src.slice(src.indexOf("<script>") + 8, src.lastIndexOf("</script>"));
new vm.Script(script);  // 전체 스크립트의 구문 검사
function section(start, end) {
  const i = script.indexOf(start);
  const j = script.indexOf(end, i);
  assert.ok(i >= 0 && j > i, start);
  return script.slice(i, j);
}
const {model, world} = JSON.parse(readFileSync(0, "utf8"));
const events = {}, controls = {};
const document = {
  getElementById(id) {
    return controls[id] ??= {addEventListener(event, fn) { events[id + event] = fn; }};
  }
};
let file;
const env = vm.createContext({
  document, model, world, Blob,
  status(msg, level) { if (level === "err") throw Error(msg); },
  clearScopes() {}, fitView() {}, select() {},
  download(blob) { file = blob; },
});
vm.runInContext([
  "let nextId, path;",
  section("const SAVE_NAME =", "let model ="),
  section("function fixModel(", "let drag ="),
  section("function scopeCsv(", "function download("),
  section("function pyRepr(", 'document.getElementById("btnRun").addEventListener'),
  section('document.getElementById("btnSave").addEventListener', "new MutationObserver("),
  "restoreSettings(model);"
].join("\n"), env);

for (const [frame, n] of [["quad_x", 4], ["hexa_x", 6], ["octo_x", 8]]) {
  env.frame = frame;
  assert.equal(vm.runInContext('nInOf({type:"QuadPlant",params:{frame}})', env), n);
  assert.equal(vm.runInContext('nOutOf({type:"Mixer",params:{frame}})', env), n);
}
const wires = world.wires.length;
vm.runInContext("fixModel(world)", env);
assert.equal(world.wires.length, wires);
assert.equal(controls.inDt.value, "0.004");
model.blocks.find(b => b.name === "Controller").params.Ki = 0;
controls.inDt.value = "0.002";
events.btnSaveclick();
const saved = await file.text();
controls.inDt.value = "0.01";
await events.fileLoadchange({target: {files: [file]}});
assert.equal(controls.inDt.value, "0.002");
assert.equal(controls.inTend.value, "8");
const csv = vm.runInContext('scopeCsv({t:[0,.1],labels:["a,b"],data:[[0,-2]]})', env);
assert.equal(csv, '\uFEFFtime_s,"a,b"\r\n0,0\r\n0.1,-2\r\n');
console.log(JSON.stringify({saved, code: vm.runInContext("genPython()", env)}));
