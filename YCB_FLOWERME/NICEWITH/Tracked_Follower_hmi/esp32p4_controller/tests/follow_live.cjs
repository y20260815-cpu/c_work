'use strict';
const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');
const { parseVcu, parseCtrl, csv, csvRecords } = require('../tools/follow_live.js');
const core = require('../tools/uwb_monitor_core.js');

const row = (time = 1000) => `$VCU,${time},1,1,100,200,1,0,0,0,0,0,100,-200,0.5,-0.5,0.4,-0.4,120,-130,0,0,40,45,24.5,3.2,1,0`;
const pose = 'POSE,1,2391.1,49.90,234,276';
const ctrl = 'CTRL,100,-200,120,-130,1,FOLLOW,245,32,50,42,1,0';
assert.equal(parseVcu(row()).rpm_raw2, -130);
assert.equal(parseVcu(row().replace('1000,1,1', '1000,2,1')), null);
assert.equal(parseVcu(row().replace(',120,-130,', ',,-130,')), null);
assert.equal(parseCtrl(ctrl).ageMs, 50);
assert.equal(parseCtrl('CTRL,1,2'), null);
assert.equal(core.parseLine('I2CIO,1,05,80', 0)[0].outputs, 0x80);
assert.equal(core.parseLine('I2CIO,1,055,80', 0).length, 0);
const original = [
    { ms: 10, origin: 'motor', line: row() },
    { ms: 32, origin: 'p4', line: pose },
    { ms: 40, origin: 'p4', line: ctrl },
    { ms: 41, origin: 'p4', line: '=HYPERLINK("malicious")' }
];
const exported = csv(original, core, '2026-12-15T00:00:00.000Z');
assert.match(exported, /"수신 경과 시간\(ms\)"/);
assert.match(exported, /"P4 TAG 거리\(cm\)"/);
assert.match(exported, /"239\.11"/);
assert.match(exported, /"-49\.9"/);
assert.deepEqual(csvRecords(exported), { records: original, startedAt: '2026-12-15T00:00:00.000Z' });
assert.throws(() => csvRecords(exported.replace('"32","P4"', '"1","P4"')), /데이터 오류/);
assert.throws(() => csvRecords('not,a,csv'), /형식/);

const nodes = new Map(), ctx = new Proxy({}, { get: () => () => {} });
function node(id) {
    if (!nodes.has(id)) nodes.set(id, {
        textContent: '', disabled: false, value: '', clientWidth: 800, clientHeight: 280,
        getContext: () => ctx, click() {}
    });
    return nodes.get(id);
}
let time = 0, tick, blob;
function port() {
    let pending;
    const p = {
        closed: false,
        open: async options => assert.equal(options.baudRate, 115200),
        close: async () => { p.closed = true; },
        send: async text => {
            assert(pending, 'reader must be waiting');
            pending({ done: false, value: new TextEncoder().encode(text) });
            await new Promise(resolve => setImmediate(resolve));
        },
        readable: { getReader: () => ({
            read: () => new Promise(resolve => { pending = resolve; }),
            cancel: async () => { if (pending) pending({ done: true }); },
            releaseLock() {}
        }) }
    };
    return p;
}
const m = port(), p = port(), choices = [m, p];
const env = {
    UwbMonitor: core, TextDecoder, TextEncoder, Blob, Date, Number, Math,
    URL: { createObjectURL: b => { blob = b; return 'blob:test'; }, revokeObjectURL() {} },
    performance: { now: () => time }, window: { devicePixelRatio: 1, confirm: () => true },
    navigator: { serial: { requestPort: async () => choices.shift() } },
    document: { getElementById: node, createElement: () => ({ click() {} }) },
    setInterval: fn => { tick = fn; }, setTimeout: () => {}, console
};
node('followChart').checked = true;
vm.runInNewContext(fs.readFileSync(require.resolve('../tools/follow_live.js'), 'utf8'), env);
(async () => {
    assert.equal(node('rpm').textContent, '--');
    await node('connect').onclick();
    time = 100; await m.send(row().slice(0, 20));
    time = 200; await m.send(row().slice(20) + '\n');
    time = 400; await node('p4connect').onclick();
    time = 600; await p.send(pose + '\r\n' + ctrl + '\n');
    tick();
    assert.equal(node('rpm').textContent, '120.0 / -130.0');
    assert.equal(node('pose').textContent, '239.1 cm / -49.9°');
    assert.equal(node('p4ctrl').textContent, 'FOLLOW / 100 / -200');
    assert.match(node('count').textContent, /통합 3행/);
    node('chartTime').value = '0.2'; node('chartTime').oninput();
    assert.equal(node('followChart').checked, false);
    assert.equal(node('chartTimeLabel').textContent, '0.2초');
    node('csv').onclick();
    const saved = await blob.text();
    assert.deepEqual(csvRecords(saved).records.map(r => [r.ms, r.origin]), [[200, 'motor'], [600, 'p4'], [600, 'p4']]);
    assert.ok(csvRecords(saved).startedAt.endsWith('Z'));
    time = 700;
    await p.send('I2CIO,1,05,00\nI2CIO,1,05,80\nI2CIO,1,05,00\n');
    tick();
    assert.equal(node('i2cIn2').textContent, '1');
    assert.equal(node('i2cIn1').textContent, '0');
    assert.equal(node('i2cOut7').textContent, '0');
    assert.match(node('i2cBuzzer').textContent, /1회/);
    assert.match(node('i2cStatus').textContent, /IN 0x05.*OUT 0x00/);
    time = 750;
    await p.send('I2CIO,0,00,00\n');
    tick();
    assert.equal(node('i2cIn2').textContent, '–');
    assert.match(node('i2cStatus').textContent, /응답 없음/);
    await p.send('I2CIO,0,00,00,2,05\n');
    tick();
    assert.match(node('i2cStatus').textContent, /0x21 주소 응답 없음.*0x20, 0x22/);
    time = 2200; tick();
    assert.equal(node('rpm').textContent, '--');
    assert.equal(node('pose').textContent, '--');
    await node('disconnect').onclick();
    await node('p4disconnect').onclick();
    assert(m.closed && p.closed);
    node('clear').onclick();
    await node('import').onchange({ target: { files: [{
        name: '통합.csv', size: saved.length, text: async () => saved
    }], value: '통합.csv' } });
    assert.match(node('count').textContent, /통합 3행/);
    assert.equal(node('pose').textContent, '239.1 cm / -49.9°');
    assert.equal(node('connect').disabled, true);
    node('csv').onclick();
    assert.deepEqual(csvRecords(await blob.text()), csvRecords(saved));
    console.log('follow_live: dual serial, common time, unified CSV, import, validity and disconnect passed');
})().catch(error => { console.error(error); process.exitCode = 1; });
