'use strict';
const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');

const file = process.argv[2];
if (!file) throw new Error('Provide the path to Motor Driver Moniter.html');
const html = fs.readFileSync(file, 'utf8');
const script = html.match(/<script>([\s\S]*?)<\/script>/);
assert.ok(script, 'monitor script is present');

const elements = new Map();
const drawing = [];
const ctx = new Proxy({}, { get: (_, name) => (...args) => {
  drawing.push([name, ...args]);
  if (name === 'measureText') return { width: 50 };
} });
function element(id) {
  if (!elements.has(id)) elements.set(id, {
    id, textContent: '', innerHTML: '', className: '', dataset: {}, style: {},
    hidden: false, disabled: false, value: id === 'demo-protocol' ? 'SM' : '',
    classList: { toggle() {}, add() {}, remove() {} },
    setAttribute() {}, addEventListener() {}, querySelector() { return element(id + '-strong'); },
    querySelectorAll() { return []; },
    getBoundingClientRect() { return { width: 800, height: 200, left: 0, top: 0, bottom: 200 }; },
    getContext() { return ctx; }, click() {}
  });
  return elements.get(id);
}
const context = vm.createContext({
  document: { getElementById: element, createElement: () => element('download') },
  window: { devicePixelRatio: 1, addEventListener() {} },
  navigator: {}, performance: { now: () => 1000 }, TextDecoder,
  Blob, URL: { createObjectURL: () => 'blob:test', revokeObjectURL() {} },
  setInterval, clearInterval, console
});
vm.runInContext(script[1], context, { filename: file });
const evaluate = expression => vm.runInContext(expression, context);

const vcu = '$VCU,100,0,0,2048,1024,1,0,0,0,60,24,500,-500,0.5,-0.5,0.4,-0.4,1200,-1300,1100,-1200,35,32,48.5,10.2,0,0';
const fndFrame = vcu + ',0'.repeat(14) + ',192';
assert.equal(evaluate(`parseVcuLine(${JSON.stringify(fndFrame)}).fnd_pattern`), 192);
const invalidAdcFrame = fndFrame.replace(',2048,1024,1,0,', ',2048,65535,1,0,');
assert.equal(evaluate(`parseVcuLine(${JSON.stringify(invalidAdcFrame)}).adc2`), null);
evaluate(`renderVcu(parseVcuLine(${JSON.stringify(invalidAdcFrame)}))`);
assert.equal(element('fnr-toggle').dataset.position, 'forward');
assert.equal(element('adc2').textContent, '-- / 4095');
assert.equal(evaluate(`acceptLine(${JSON.stringify(vcu)})`), true);
assert.equal(element('vcu-view').hidden, false);
assert.equal(element('sm-extra').hidden, true);
assert.equal(element('drive-mode').textContent, 'Local');
assert.match(element('voltage').innerHTML, /48\.50/);
assert.match(element('vcu-motor1').innerHTML, /1200\.0/);
assert.match(element('vcu-motor2').innerHTML, /-1300\.0/);
assert.equal(element('emb').textContent, '해제');
// Common toggles follow Y-Driver semantics: A+/A− = FNR, B+/B− = LNR.
assert.equal(element('turn-forward').textContent, 'Left · B+');
assert.equal(element('turn-title').textContent, 'LNR 입력 · 좌/우회전');
assert.equal(element('fnr-toggle').dataset.position, 'forward');
assert.equal(element('vehicle-badge').textContent, 'Y-Driver(VCU) · Local');
assert.equal(element('adc1').textContent, '2048 / 4095');
assert.equal(element('adc2').textContent, '1024 / 4095');
assert.match(element('pwm').innerHTML, /\+40\.0.*M1/);
assert.match(element('pwm2').innerHTML, /-40\.0.*M2/);
assert.equal(element('pwm2-row').hidden, false);
assert.equal(element('turn-state').textContent, '미지원'); // legacy frame without turn fields
const vcuTurn = vcu + ',1,0';
assert.equal(evaluate(`acceptLine(${JSON.stringify(vcuTurn)})`), true);
assert.equal(element('turn-toggle').dataset.position, 'forward');
assert.equal(element('turn-state').textContent, 'Left');
const vcuVoltageAdc = vcuTurn + ',1158';
assert.equal(evaluate(`acceptLine(${JSON.stringify(vcuVoltageAdc)})`), true);
assert.equal(element('voltage-raw').textContent, 'RAW ADC 1158 / 4095 · 51k/1k');
assert.equal(element('current-raw').textContent, 'RAW ADC 미지원 (구형 펌웨어)');
assert.equal(evaluate('vcuSamples.length'), 3);
const vcuCurrentAdc = vcuVoltageAdc + ',1938,1200,1100,0,0,0,0,1938,1158,2000,2100';
assert.equal(evaluate(`acceptLine(${JSON.stringify(vcuCurrentAdc)})`), true);
assert.equal(element('current-raw').textContent, 'RAW ADC 1938 / 4095 · PA6(pAN7)');
assert.equal(evaluate('vcuSamples[vcuSamples.length-1].adc_raw7'), 1158);
assert.equal(evaluate('vcuSamples.length'), 4);
assert.equal(evaluate(`acceptLine(${JSON.stringify(vcu.replace(',48.5,', ',,'))})`), false);
assert.equal(evaluate(`parseVcuLine(${JSON.stringify(vcuTurn + ',4096')}).voltage_adc`), null);
assert.equal(evaluate('vcuSamples.length'), 4);
evaluate("acceptLine('$RESET,0x00000000,POWER')");
assert.match(element('vcu-log').textContent, /MCU 재시작/);
assert.equal(evaluate(`acceptLine(${JSON.stringify('$VER,YDRIVER,1.0.0,Dec  1 2026 17:00:00')})`), true);
assert.equal(element('fw-version').textContent, 'FW YDRIVER · v1.0.0 · Dec  1 2026 17:00:00');
assert.equal(evaluate(`acceptLine(${JSON.stringify('$VER,broken')})`), false);

const sm = '$SM,100,2048,1500,1,0,0,1,1,35,1800,75.2,390,3.8,1700,26.4,2100,1320,1,31,182,300';
assert.equal(evaluate(`acceptLine(${JSON.stringify(sm)})`), true);
assert.equal(element('sm-extra').hidden, false);
assert.equal(element('vcu-view').hidden, true);
assert.equal(element('turn-forward').textContent, 'UP · B+');
assert.match(element('vehicle-badge').textContent, /^SM · /);
assert.equal(element('pwm2-row').hidden, true);
assert.match(element('voltage').innerHTML, /75\.200/);
assert.equal(evaluate('samples.length'), 1);

evaluate('setDisplayPaused(true)');
evaluate(`acceptLine(${JSON.stringify(vcu)})`);
assert.equal(element('vcu-view').hidden, false);
evaluate('setDisplayPaused(false)');
assert.match(element('vcu-motor1').innerHTML, /1200\.0/);
evaluate('clearData()');
assert.equal(evaluate('samples.length + vcuSamples.length'), 0);
assert.equal(element('vehicle-badge').textContent, '수신 대기');
assert.equal(element('fw-version').textContent, '');
assert.equal(element('save').disabled, true);
evaluate("hiddenVcuSeries.clear()");
drawing.length = 0;
evaluate(`drawVcuEventOverlay([
  { receivedAt: 3000, can_cmd1: 1, can_cmd2: 1, emb_brake: 0 },
  { receivedAt: 3400, can_cmd1: 0, can_cmd2: 0, emb_brake: 0 },
  { receivedAt: 6000, can_cmd1: 0, can_cmd2: 0, emb_brake: 1, brake_apply_ms: 1265, brake_request_ms: 1000 }
], { start: 0, end: 60000 })`);
const label = drawing.find(call => call[0] === 'fillText' && String(call[1]).includes('1265 ms'));
assert.ok(label);
assert.match(label[1], /요청 1000 ms/);
const expectedEnd = 38 + 6000 * 716 / 60000;
const expectedStart = expectedEnd - 1265 * 716 / 60000;
assert.ok(drawing.some(call => call[0] === 'moveTo' && Math.abs(call[1] - expectedStart) < 1e-8));
assert.ok(drawing.some(call => call[0] === 'lineTo' && Math.abs(call[1] - expectedEnd) < 1e-8));
console.log('SM and VCU protocol, switching, pause and clear tests passed.');
