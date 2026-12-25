(function (root) {
    'use strict';
    const motorFields = ['time_ms', 'source', 'can_ready', 'adc1', 'adc2', 'fnr1', 'fnr2',
        'toggle', 'button', 'accel_raw', 'byte3_raw', 'can_cmd1', 'can_cmd2',
        'target_pwm1', 'target_pwm2', 'drive_pwm1', 'drive_pwm2', 'rpm_raw1', 'rpm_raw2',
        'reserved1', 'reserved2', 'fet_temp', 'motor_temp', 'voltage', 'current',
        'emb_brake', 'error'];
    function parseVcu(line) {
        const parts = line.trim().split(',');
        if (parts[0] !== '$VCU' || parts.length < motorFields.length + 1) return null;
        const data = {};
        for (let i = 0; i < motorFields.length; i++) {
            const text = parts[i + 1].trim();
            const value = text === '' ? NaN : Number(text);
            if (!Number.isFinite(value) && motorFields[i] !== 'adc1' && motorFields[i] !== 'adc2') return null;
            data[motorFields[i]] = Number.isFinite(value) ? value : null;
        }
        if (!Number.isInteger(data.time_ms) || data.time_ms < 0 || data.time_ms > 4294967295) return null;
        if (['source', 'can_ready', 'fnr1', 'fnr2', 'emb_brake'].some(k => data[k] !== 0 && data[k] !== 1)) return null;
        if (['toggle', 'button', 'accel_raw', 'byte3_raw', 'error'].some(k =>
            !Number.isInteger(data[k]) || data[k] < 0 || data[k] > 255)) return null;
        return data;
    }
    function parseCtrl(line) {
        const clean = line.replace(/\x1b\[[0-9;]*m/g, '');
        const m = /(?:^|\s)CTRL,(-?\d+),(-?\d+),(-?\d+),(-?\d+),([01]),([^,\r\n]+),(\d+),(\d+),(\d+),(\d+),([01]),([01])(?=\s|$)/.exec(clean);
        if (!m) return null;
        return { type: 'ctrl', left: +m[1], right: +m[2], rpm1: +m[3], rpm2: +m[4],
            feedbackValid: +m[5], state: m[6], voltage: +m[7] / 10, current: +m[8] / 10,
            ageMs: +m[9], sequence: +m[10], txOk: +m[11], brake: +m[12] };
    }
    // Firmware POSE uses the controller's sign; the LCD displays its opposite.
    const lcdAngleDeg = angleDeg => -angleDeg;
    const columns = [
        ['수신 경과 시간(ms)', 'ms'], ['데이터 출처', 'origin'], ['데이터 종류', 'kind'],
        ['수집 시작 시각(UTC)', 'startedAt'],
        ['운반차 장치 시간(ms)', 'deviceTime'], ['운반차 제어 입력(0=LOCAL,1=CAN)', 'input'],
        ['운반차 CAN 준비(0/1)', 'ready'], ['운반차 M1 CAN 명령', 'motorCmd1'],
        ['운반차 M2 CAN 명령', 'motorCmd2'], ['운반차 M1 목표 PWM(%)', 'target1'],
        ['운반차 M2 목표 PWM(%)', 'target2'], ['운반차 M1 출력 PWM(%)', 'drive1'],
        ['운반차 M2 출력 PWM(%)', 'drive2'], ['운반차 M1 추정 RPM', 'motorRpm1'],
        ['운반차 M2 추정 RPM', 'motorRpm2'], ['운반차 전압(V)', 'motorVoltage'],
        ['운반차 전류(A)', 'motorCurrent'], ['운반차 FET 온도(°C)', 'fet'],
        ['운반차 모터 온도(°C)', 'motorTemp'], ['운반차 브레이크(1=체결)', 'motorBrake'],
        ['운반차 오류 코드', 'motorError'], ['P4 앵커 A0 거리(cm)', 'a0'],
        ['P4 앵커 A1 거리(cm)', 'a1'], ['P4 앵커 A2 거리(cm)', 'a2'],
        ['P4 앵커 유효 비트마스크', 'mask'], ['P4 앵커 수신 경과(ms)', 'age'],
        ['P4 TAG 위치 유효(0/1)', 'valid'], ['P4 TAG 거리(cm)', 'distance'],
        ['P4 TAG 각도(°)', 'angle'], ['P4 UWB 진단', 'quality'],
        ['P4 UWB 위치 유지(0/1)', 'held'], ['P4 UWB 잔차(cm)', 'residual'],
        ['P4 제어 상태', 'state'], ['P4 M1 CAN 명령', 'p4Cmd1'], ['P4 M2 CAN 명령', 'p4Cmd2'],
        ['P4 M1 피드백 RPM', 'p4Rpm1'], ['P4 M2 피드백 RPM', 'p4Rpm2'],
        ['P4 CAN 피드백 유효(0/1)', 'feedbackValid'], ['P4 CAN 피드백 경과(ms)', 'feedbackAge'],
        ['P4 CAN 전송 성공(0/1)', 'txOk'], ['P4 브레이크 명령(1=체결)', 'p4Brake'],
        ['UWB 측정 순번', 'measurement'],
        ['A0 STS quality', 'a0Sts'], ['A0 first-path power(dBm)', 'a0Fp'], ['A0 RX power(dBm)', 'a0Rx'],
        ['A0 DS 결과 코드', 'a0Result'], ['A0 성공 누계', 'a0Success'], ['A0 실패 누계', 'a0Failure'],
        ['A0 timeout 누계', 'a0Timeout'], ['A0 CRC 오류 누계', 'a0Crc'], ['A0 STS 오류 누계', 'a0StsError'],
        ['A0 Poll RX 누계', 'a0PollRx'], ['A0 Response TX 성공 누계', 'a0ResponseTxOk'], ['A0 Response TX 실패 누계', 'a0ResponseTxFail'], ['A0 Final RX 누계', 'a0FinalRx'], ['A0 Result TX 성공 누계', 'a0ResultTxOk'], ['A0 Result TX 실패 누계', 'a0ResultTxFail'],
        ['A1 STS quality', 'a1Sts'], ['A1 first-path power(dBm)', 'a1Fp'], ['A1 RX power(dBm)', 'a1Rx'],
        ['A1 DS 결과 코드', 'a1Result'], ['A1 성공 누계', 'a1Success'], ['A1 실패 누계', 'a1Failure'],
        ['A1 timeout 누계', 'a1Timeout'], ['A1 CRC 오류 누계', 'a1Crc'], ['A1 STS 오류 누계', 'a1StsError'],
        ['A1 Poll RX 누계', 'a1PollRx'], ['A1 Response TX 성공 누계', 'a1ResponseTxOk'], ['A1 Response TX 실패 누계', 'a1ResponseTxFail'], ['A1 Final RX 누계', 'a1FinalRx'], ['A1 Result TX 성공 누계', 'a1ResultTxOk'], ['A1 Result TX 실패 누계', 'a1ResultTxFail'],
        ['A2 STS quality', 'a2Sts'], ['A2 first-path power(dBm)', 'a2Fp'], ['A2 RX power(dBm)', 'a2Rx'],
        ['A2 DS 결과 코드', 'a2Result'], ['A2 성공 누계', 'a2Success'], ['A2 실패 누계', 'a2Failure'],
        ['A2 timeout 누계', 'a2Timeout'], ['A2 CRC 오류 누계', 'a2Crc'], ['A2 STS 오류 누계', 'a2StsError'],
        ['A2 Poll RX 누계', 'a2PollRx'], ['A2 Response TX 성공 누계', 'a2ResponseTxOk'], ['A2 Response TX 실패 누계', 'a2ResponseTxFail'], ['A2 Final RX 누계', 'a2FinalRx'], ['A2 Result TX 성공 누계', 'a2ResultTxOk'], ['A2 Result TX 실패 누계', 'a2ResultTxFail'],
        ['P4 I²C 유효(0/1)', 'i2cValid'], ['P4 I²C 입력(HEX)', 'i2cInputs'],
        ['P4 I²C 출력(HEX)', 'i2cOutputs'], ['P4 I²C 오류 코드', 'i2cError'],
        ['P4 I²C 주소 응답 마스크', 'i2cAddressAcks'],
        ['P4 ADC 유효(0/1)', 'adcValid'], ['P4 ADC AIN0(mV)', 'adcMv0'],
        ['P4 ADC AIN1(mV)', 'adcMv1'], ['P4 ADC AIN2(mV)', 'adcMv2'],
        ['P4 ADC AIN3(mV)', 'adcMv3'],
        ['P4 ADC AIN0 정규화(0~1)', 'adcNorm0'], ['P4 ADC AIN1 쓰로틀(0~1)', 'adcNorm1'],
        ['P4 ADC AIN2 정규화(0~1)', 'adcNorm2'], ['P4 ADC AIN3 정규화(0~1)', 'adcNorm3'],
        ['P4 ADC 오류 코드', 'adcError'],
        ['원본 로그(JSON 문자열)', 'original']
    ];
    const hexByte = value => '0x' + value.toString(16).toUpperCase().padStart(2, '0');
    const i2cErrors = ['', 'I²C 버스 초기화 실패', '0x21 주소 응답 없음', 'I²C 버스 타임아웃',
        'PCA9555 초기 설정 실패', '입력 레지스터 읽기 실패', '출력 레지스터 읽기 실패'];
    const adcErrors = ['', 'I²C 버스 초기화 실패', '0x48 주소 응답 없음', 'I²C 버스 타임아웃',
        'ADS1115 설정 쓰기 실패', '변환 결과 읽기 실패'];
    function cell(value) {
        let text = value == null ? '' : String(value);
        if (/^[=+\-@\t\r]/.test(text) && !Number.isFinite(Number(text))) text = "'" + text;
        return '"' + text.replace(/"/g, '""') + '"';
    }
    function parseCsv(text) {
        const rows = [], row = [];
        let value = '', quoted = false, closed = false;
        text = text.replace(/^\ufeff/, '');
        for (let i = 0; i < text.length; i++) {
            const ch = text[i];
            if (quoted) {
                if (ch === '"' && text[i + 1] === '"') { value += '"'; i++; }
                else if (ch === '"') { quoted = false; closed = true; }
                else value += ch;
            } else if (ch === '"' && !value && !closed) quoted = true;
            else if (ch === ',' || ch === '\n' || ch === '\r') {
                row.push(value); value = ''; closed = false;
                if (ch !== ',') {
                    if (ch === '\r' && text[i + 1] === '\n') i++;
                    rows.push(row.splice(0));
                    if (rows.length > 100001) throw new Error('CSV 행 수가 수집 한도를 초과했습니다.');
                }
            } else {
                if (closed) throw new Error('CSV 따옴표 형식 오류');
                value += ch;
            }
        }
        if (quoted) throw new Error('CSV 따옴표가 닫히지 않았습니다.');
        if (value || row.length || closed) { row.push(value); rows.push(row); }
        return rows;
    }
    function describe(record, core, startedAt) {
        const result = { ms: record.ms, origin: record.origin === 'motor' ? '운반차' : 'P4',
            kind: '기타 원본', startedAt, original: JSON.stringify(record.line) };
        if (record.origin === 'motor') {
            const d = parseVcu(record.line);
            if (d) Object.assign(result, { kind: 'VCU', deviceTime: d.time_ms, input: d.source, ready: d.can_ready,
                motorCmd1: d.can_cmd1, motorCmd2: d.can_cmd2, target1: Number((d.target_pwm1 * 100).toFixed(1)),
                target2: Number((d.target_pwm2 * 100).toFixed(1)), drive1: Number((d.drive_pwm1 * 100).toFixed(1)),
                drive2: Number((d.drive_pwm2 * 100).toFixed(1)),
                motorRpm1: d.rpm_raw1, motorRpm2: d.rpm_raw2, motorVoltage: d.voltage,
                motorCurrent: d.current, fet: d.fet_temp, motorTemp: d.motor_temp,
                motorBrake: d.emb_brake, motorError: d.error });
        } else {
            const parsed = core.parseLine(record.line, record.ms);
            const ctrl = parseCtrl(record.line);
            if (ctrl) parsed.push(ctrl);
            for (const d of parsed) {
                result.kind = result.kind === '기타 원본' ? d.type.toUpperCase() : result.kind + '+' + d.type.toUpperCase();
                if (d.type === 'anchors') Object.assign(result, { a0: d.a0, a1: d.a1, a2: d.a2, mask: d.mask, age: d.ageMs });
                if (d.type === 'range') Object.assign(result, { a0: d.a0, a1: d.a1, a2: d.a2, mask: d.mask,
                    valid: d.valid, quality: d.status, held: d.held, residual: d.residual });
                if (d.type === 'diag') Object.assign(result, {
                    measurement: d.measurement,
                    a0Sts: d.a0Sts, a0Fp: d.a0Fp, a0Rx: d.a0Rx, a0Result: d.a0Result,
                    a0Success: d.a0Success, a0Failure: d.a0Failure, a0Timeout: d.a0Timeout,
                    a0Crc: d.a0Crc, a0StsError: d.a0StsError,
                    a0PollRx: d.a0PollRx, a0ResponseTxOk: d.a0ResponseTxOk,
                    a0ResponseTxFail: d.a0ResponseTxFail, a0FinalRx: d.a0FinalRx,
                    a0ResultTxOk: d.a0ResultTxOk, a0ResultTxFail: d.a0ResultTxFail,
                    a1Sts: d.a1Sts, a1Fp: d.a1Fp, a1Rx: d.a1Rx, a1Result: d.a1Result,
                    a1Success: d.a1Success, a1Failure: d.a1Failure, a1Timeout: d.a1Timeout,
                    a1Crc: d.a1Crc, a1StsError: d.a1StsError,
                    a1PollRx: d.a1PollRx, a1ResponseTxOk: d.a1ResponseTxOk,
                    a1ResponseTxFail: d.a1ResponseTxFail, a1FinalRx: d.a1FinalRx,
                    a1ResultTxOk: d.a1ResultTxOk, a1ResultTxFail: d.a1ResultTxFail,
                    a2Sts: d.a2Sts, a2Fp: d.a2Fp, a2Rx: d.a2Rx, a2Result: d.a2Result,
                    a2Success: d.a2Success, a2Failure: d.a2Failure, a2Timeout: d.a2Timeout,
                    a2Crc: d.a2Crc, a2StsError: d.a2StsError,
                    a2PollRx: d.a2PollRx, a2ResponseTxOk: d.a2ResponseTxOk,
                    a2ResponseTxFail: d.a2ResponseTxFail, a2FinalRx: d.a2FinalRx,
                    a2ResultTxOk: d.a2ResultTxOk, a2ResultTxFail: d.a2ResultTxFail
                });
                if (d.type === 'pose') Object.assign(result, { valid: d.valid, distance: Number(d.distanceCm.toFixed(2)), angle: lcdAngleDeg(d.angleDeg) });
                if (d.type === 'i2cio') Object.assign(result, { i2cValid: d.valid,
                    i2cInputs: d.valid ? hexByte(d.inputs) : '', i2cOutputs: d.valid ? hexByte(d.outputs) : '',
                    i2cError: d.error, i2cAddressAcks: hexByte(d.addressAcks) });
                if (d.type === 'adc') Object.assign(result, { adcValid: d.valid,
                    adcMv0: d.mv0.toFixed(1), adcMv1: d.mv1.toFixed(1),
                    adcMv2: d.mv2.toFixed(1), adcMv3: d.mv3.toFixed(1),
                    adcNorm0: d.norm0.toFixed(2), adcNorm1: d.norm1.toFixed(2),
                    adcNorm2: d.norm2.toFixed(2), adcNorm3: d.norm3.toFixed(2),
                    adcError: d.error });
                if (d.type === 'ctrl') Object.assign(result, { state: d.state, p4Cmd1: d.left, p4Cmd2: d.right,
                    p4Rpm1: d.rpm1, p4Rpm2: d.rpm2, feedbackValid: d.feedbackValid,
                    feedbackAge: d.ageMs, txOk: d.txOk, p4Brake: d.brake });
            }
        }
        return result;
    }
    function csv(records, core, startedAt = '') {
        return '\ufeff' + columns.map(c => cell(c[0])).join(',') + '\r\n' +
            records.map(record => {
                const data = describe(record, core, startedAt);
                return columns.map(c => cell(data[c[1]])).join(',');
            }).join('\r\n');
    }
    function csvRecords(text) {
        const rows = parseCsv(text);
        if (!rows.length || rows[0].length !== columns.length ||
            columns.some((c, i) => rows[0][i] !== c[0])) throw new Error('지원하는 통합 CSV 형식이 아닙니다.');
        let previous = -1, startedAt = null;
        const records = rows.slice(1).map((row, i) => {
            if (row.length !== columns.length || !row[0].trim()) throw new Error('CSV ' + (i + 2) + '행 형식 오류');
            const ms = Number(row[0]), origin = row[1] === '운반차' ? 'motor' : row[1] === 'P4' ? 'p4' : null;
            if (startedAt === null) startedAt = row[3];
            if (row[3] !== startedAt || (startedAt && !Number.isFinite(Date.parse(startedAt))))
                throw new Error('CSV ' + (i + 2) + '행 수집 시작 시각 오류');
            let line;
            try { line = JSON.parse(row[row.length - 1]); }
            catch (error) { throw new Error('CSV ' + (i + 2) + '행 원본 로그 형식 오류'); }
            if (!Number.isFinite(ms) || ms < previous || ms < 0 || !origin || typeof line !== 'string' ||
                !line || line.length > 65536 || /[\r\n]/.test(line)) throw new Error('CSV ' + (i + 2) + '행 데이터 오류');
            previous = ms;
            return { ms, origin, line };
        });
        return { records, startedAt: startedAt || '' };
    }
    if (typeof module !== 'undefined' && module.exports) {
        module.exports = { parseVcu, parseCtrl, csv, csvRecords };
        return;
    }
    const $ = id => document.getElementById(id), core = root.UwbMonitor;
    const maxRows = 100000, maxBytes = 20 * 1024 * 1024;
    const connections = {
        motor: { port: null, reader: null, reading: null, stopping: false, lastRx: 0 },
        p4: { port: null, reader: null, reading: null, stopping: false, lastRx: 0 }
    };
    let connecting = false, importing = false, full = false, mode = 'idle', started = performance.now(), startedAt = '';
    let records = [], motor = [], poses = [], latest = {}, bytes = 0, bad = 0, segment = 0, previousDeviceTime = null;
    let buzzerOnCount = 0;
    const motorIds = ['source', 'command', 'target', 'drive', 'rpm', 'power', 'temp', 'brake'];
    const p4Ids = ['anchors', 'pose', 'p4ctrl', 'quality'];
    const statusId = origin => origin === 'motor' ? 'status' : 'p4status';
    function fail(error) { $('error').textContent = error.message || String(error); }
    function buttons() {
        $('connect').disabled = !!connections.motor.port || connecting || importing || full || mode === 'file';
        $('p4connect').disabled = !!connections.p4.port || connecting || importing || full || mode === 'file';
        $('disconnect').disabled = !connections.motor.port || connections.motor.stopping;
        $('p4disconnect').disabled = !connections.p4.port || connections.p4.stopping;
        $('import').disabled = !!connections.motor.port || !!connections.p4.port || connecting || importing;
        $('clear').disabled = connecting || importing;
    }
    function reset() {
        records = []; motor = []; poses = []; latest = {}; bytes = 0; bad = 0;
        buzzerOnCount = 0;
        segment = 0; previousDeviceTime = null; full = false; started = performance.now();
        for (const c of Object.values(connections)) c.lastRx = 0;
        if (!connections.motor.port && !connections.p4.port) mode = 'idle';
        startedAt = mode === 'live' && (connections.motor.port || connections.p4.port) ? new Date().toISOString() : '';
        $('status').textContent = '운반차: ' + (connections.motor.port ? '연결됨 · 읽기 전용' : '연결 안 됨');
        $('p4status').textContent = 'P4: ' + (connections.p4.port ? '연결됨 · 읽기 전용' : '연결 안 됨');
        $('followChart').checked = true; $('chartTime').value = '0';
        $('error').textContent = '';
        [...motorIds, ...p4Ids].forEach(id => { $(id).textContent = '--'; });
        $('log').textContent = '수신 대기';
    }
    function accept(record) {
        if (!record.line) return;
        const size = new TextEncoder().encode(record.line).length + 64;
        if (records.length >= maxRows || bytes + size > maxBytes) {
            full = true; throw new Error('통합 기록 한도에 도달했습니다. CSV 저장 후 초기화하세요.');
        }
        records.push(record); bytes += size;
        if (record.origin === 'motor') {
            const d = parseVcu(record.line);
            if (!d) { if (record.line.trim().startsWith('$VCU,')) bad++; return; }
            if (previousDeviceTime !== null && d.time_ms < previousDeviceTime) segment++;
            previousDeviceTime = d.time_ms;
            d.received_ms = record.ms; d.segment = segment; motor.push(d); latest.motor = d;
        } else {
            const events = core.parseLine(record.line, record.ms), ctrl = parseCtrl(record.line);
            if (ctrl) events.push(ctrl);
            for (const d of events) {
                if (d.type === 'i2cio' && d.valid && (d.outputs & 0x80) &&
                    !(latest.i2cio?.valid && (latest.i2cio.outputs & 0x80))) buzzerOnCount++;
                d.received_ms = record.ms; latest[d.type] = d;
                if (d.type === 'pose') poses.push(d);
            }
        }
    }
    async function disconnect(origin) {
        const c = connections[origin];
        if (!c.port || c.stopping) return;
        c.stopping = true; buttons();
        try {
            if (c.reader) await c.reader.cancel();
            if (c.reading) await c.reading;
        } catch (error) { fail(error); }
    }
    async function consume(origin) {
        const c = connections[origin], decoder = new TextDecoder();
        const lines = new core.Lines(line => accept({ ms: Math.round(performance.now() - started), origin, line }));
        let ended = false;
        try {
            c.reader = c.port.readable.getReader(); buttons();
            while (!c.stopping) {
                const result = await c.reader.read();
                if (result.done) { ended = true; break; }
                c.lastRx = performance.now();
                lines.push(decoder.decode(result.value, { stream: true }));
            }
            if (ended && !c.stopping) { lines.push(decoder.decode()); lines.finish(); }
        } catch (error) {
            fail(error);
            if (full) {
                const other = origin === 'motor' ? 'p4' : 'motor';
                disconnect(other).catch(fail);
            }
        } finally {
            if (c.reader) c.reader.releaseLock();
            c.reader = null;
            try { await c.port.close(); } catch (error) { fail(error); }
            c.port = null; c.reading = null; c.stopping = false;
            $(statusId(origin)).textContent = (origin === 'motor' ? '운반차' : 'P4') + ': 연결 종료 · 기록 유지';
            buttons(); render();
        }
    }
    async function connect(origin) {
        connecting = true; buttons();
        try {
            if (!navigator.serial) throw new Error('Web Serial 미지원: Chrome/Edge의 보안 컨텍스트에서 여세요.');
            const selected = await navigator.serial.requestPort();
            const other = connections[origin === 'motor' ? 'p4' : 'motor'];
            if (other.port === selected) throw new Error('두 장치에는 서로 다른 시리얼 포트를 선택하세요.');
            await selected.open({ baudRate: 115200 });
            if (mode === 'idle') { started = performance.now(); startedAt = new Date().toISOString(); mode = 'live'; }
            const c = connections[origin]; c.port = selected; c.stopping = false;
            $('error').textContent = '';
            $(statusId(origin)).textContent = (origin === 'motor' ? '운반차' : 'P4') + ': 연결됨 · 읽기 전용';
            c.reading = consume(origin);
        } catch (error) { fail(error); }
        finally { connecting = false; buttons(); }
    }
    $('connect').onclick = () => connect('motor');
    $('p4connect').onclick = () => connect('p4');
    $('disconnect').onclick = () => disconnect('motor');
    $('p4disconnect').onclick = () => disconnect('p4');
    $('clear').onclick = () => {
        if (records.length && !window.confirm('저장하지 않은 통합 기록을 삭제할까요?')) return;
        reset(); buttons(); render();
    };
    $('csv').onclick = () => {
        if (!records.length) { fail(new Error('저장할 통합 데이터가 없습니다.')); return; }
        const url = URL.createObjectURL(new Blob([csv(records, core, startedAt)], { type: 'text/csv;charset=utf-8' }));
        const a = document.createElement('a'); a.href = url;
        a.download = '통합_추종_운반차_' + new Date().toISOString().replace(/[:.]/g, '-') + '.csv'; a.click();
        setTimeout(() => URL.revokeObjectURL(url), 1000);
    };
    $('import').onchange = async event => {
        const file = event.target.files[0];
        if (!file) return;
        try {
            if (file.size > 128 * 1024 * 1024) throw new Error('불러올 파일은 128 MiB 이하여야 합니다.');
            if (records.length && !window.confirm('현재 통합 기록을 지우고 로그를 불러올까요?')) return;
            importing = true; buttons();
            const text = await file.text();
            let incoming, importedStart = '';
            if (/^\ufeff?"수신 경과 시간\(ms\)"/.test(text)) {
                const decoded = csvRecords(text); incoming = decoded.records; importedStart = decoded.startedAt;
            }
            else {
                let offset = 0, prev = null, last = 0;
                incoming = text.split(/\r?\n/).filter(Boolean).map(line => {
                    const d = parseVcu(line);
                    if (d) {
                        if (prev === null) offset = -d.time_ms;
                        else if (d.time_ms < prev) offset = last + 1 - d.time_ms;
                        last = d.time_ms + offset; prev = d.time_ms;
                    }
                    return { ms: last, origin: 'motor', line };
                });
            }
            if (!incoming.length) throw new Error('불러올 기록이 없습니다.');
            if (incoming.length > maxRows || incoming.some(r => r.line.length > 65536) ||
                incoming.reduce((sum, r) => sum + new TextEncoder().encode(r.line).length + 64, 0) > maxBytes)
                throw new Error('불러올 기록이 수집 한도를 초과했습니다.');
            reset(); mode = 'file'; startedAt = importedStart;
            for (const r of incoming) accept(r);
            if (!motor.length && !Object.keys(latest).length) throw new Error('지원하는 P4 또는 $VCU 데이터가 없습니다.');
            $('status').textContent = '파일: ' + file.name + ' · ' + (incoming.some(r => r.origin === 'p4') ? '통합 수신 시각' : '단독 기록');
            $('p4status').textContent = incoming.some(r => r.origin === 'p4') ? 'P4: 파일 기록' : 'P4: 기록 없음';
        } catch (error) { fail(error); }
        finally { importing = false; buttons(); event.target.value = ''; render(); }
    };
    function chartPose(end) {
        const canvas = $('chartPose'), ctx = canvas.getContext('2d');
        const w = canvas.clientWidth, h = canvas.clientHeight, ratio = window.devicePixelRatio || 1;
        if (!w || !h) return;
        canvas.width = Math.round(w * ratio); canvas.height = Math.round(h * ratio);
        ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
        // Shared left/right padding with chartMotor() keeps the two stacked
        // panels' time axes pixel-aligned even though only one side's axis
        // labels are drawn in each panel.
        const p = { l: 56, r: 84, t: 15, b: 25 };
        const tag = poses.filter(s => s.received_ms >= end - 60000 && s.received_ms <= end);
        // Distance and angle axes are fixed (not auto-scaled) so the whole
        // expected range is always visible at a glance, regardless of input.
        const distanceRange = 10;
        const x = t => p.l + (t - (end - 60000)) / 60000 * (w - p.l - p.r);
        const yDistance = v => p.t + (distanceRange - v) / distanceRange * (h - p.t - p.b);
        const yAngle = v => p.t + (180 - v) / 360 * (h - p.t - p.b);
        ctx.font = '11px system-ui'; ctx.strokeStyle = '#315047';
        for (const v of [0, 90, 180]) { ctx.beginPath(); ctx.moveTo(p.l, yAngle(v)); ctx.lineTo(w - p.r, yAngle(v)); ctx.stroke(); }
        ctx.fillStyle = '#f5a3ff';
        for (const v of [distanceRange, distanceRange * 0.5, 0]) ctx.fillText(v + ' m', w - p.r + 4, yDistance(v) + 4);
        ctx.fillStyle = '#5fc8ff';
        for (const v of [180, 90, 0, -90, -180]) ctx.fillText(v + '°', w - 36, yAngle(v) + 4);
        ctx.fillStyle = '#aac1b7';
        ctx.fillText('-60 s', p.l, h - 5); ctx.fillText('현재', w - 35, h - 5);
        ctx.beginPath(); ctx.strokeStyle = '#f5a3ff'; ctx.lineWidth = 2;
        let previous = null;
        for (const s of tag) {
            if (!s.valid || s.distanceCm < 0) continue;
            if (!previous || s.received_ms - previous.received_ms > 300) ctx.moveTo(x(s.received_ms), yDistance(s.distanceCm / 100));
            else ctx.lineTo(x(s.received_ms), yDistance(s.distanceCm / 100));
            previous = s;
        }
        ctx.stroke();
        ctx.beginPath(); ctx.strokeStyle = '#5fc8ff'; ctx.lineWidth = 2;
        previous = null;
        for (const s of tag) {
            if (!s.valid) continue;
            const angle = lcdAngleDeg(s.angleDeg);
            if (!previous || s.received_ms - previous.received_ms > 300) ctx.moveTo(x(s.received_ms), yAngle(angle));
            else ctx.lineTo(x(s.received_ms), yAngle(angle));
            previous = s;
        }
        ctx.stroke();
        if (!tag.length) { ctx.fillStyle = '#aac1b7'; ctx.fillText('실측 데이터 대기', p.l + 10, h / 2); }
    }
    function chartMotor(end) {
        const canvas = $('chartMotor'), ctx = canvas.getContext('2d');
        const w = canvas.clientWidth, h = canvas.clientHeight, ratio = window.devicePixelRatio || 1;
        if (!w || !h) return;
        canvas.width = Math.round(w * ratio); canvas.height = Math.round(h * ratio);
        ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
        // Same l/r padding as chartPose() so the shared time axis lines up
        // between the two stacked panels.
        const p = { l: 56, r: 84, t: 15, b: 25 };
        const motors = motor.filter(s => s.received_ms >= end - 60000 && s.received_ms <= end);
        const rpmRange = Math.ceil(motors.reduce((v, s) => Math.max(v, Math.abs(s.rpm_raw1), Math.abs(s.rpm_raw2)), 100) / 100) * 100;
        // Same -60s..end window and x() mapping as chartPose() so the two
        // stacked panels share one time axis.
        const x = t => p.l + (t - (end - 60000)) / 60000 * (w - p.l - p.r);
        const yRpm = v => p.t + (rpmRange - v) / (2 * rpmRange) * (h - p.t - p.b);
        ctx.font = '11px system-ui'; ctx.fillStyle = '#aac1b7'; ctx.strokeStyle = '#315047';
        for (const v of [rpmRange, rpmRange / 2, 0, -rpmRange / 2, -rpmRange]) {
            ctx.beginPath(); ctx.moveTo(p.l, yRpm(v)); ctx.lineTo(w - p.r, yRpm(v)); ctx.stroke();
            ctx.fillText(String(v), 4, yRpm(v) + 4);
        }
        ctx.fillText('-60 s', p.l, h - 5); ctx.fillText('현재', w - 35, h - 5);
        for (const [key, color] of [['rpm_raw1', '#5fe5d0'], ['rpm_raw2', '#ffad57']]) {
            ctx.beginPath(); ctx.strokeStyle = color; ctx.lineWidth = 2;
            let previous = null;
            for (const s of motors) {
                if (!previous || s.segment !== previous.segment || s.received_ms - previous.received_ms > 1500)
                    ctx.moveTo(x(s.received_ms), yRpm(s[key]));
                else ctx.lineTo(x(s.received_ms), yRpm(s[key]));
                previous = s;
            }
            ctx.stroke();
        }
        if (!motors.length) { ctx.fillStyle = '#aac1b7'; ctx.fillText('실측 데이터 대기', p.l + 10, h / 2); }
    }
    function render() {
        const now = performance.now(), end = mode === 'live' && (connections.motor.port || connections.p4.port) ?
            now - started : records.length ? records[records.length - 1].ms : 0;
        const fresh = (d, origin, limit) => d && end - d.received_ms <= limit &&
            (mode === 'file' || connections[origin].port);
        const d = latest.motor;
        if (fresh(d, 'motor', 1500)) {
            $('source').textContent = (d.source ? 'CAN' : 'LOCAL') + ' / ' + (d.can_ready ? '정상' : '미준비');
            $('command').textContent = d.can_cmd1 + ' / ' + d.can_cmd2;
            $('target').textContent = (d.target_pwm1 * 100).toFixed(1) + ' / ' + (d.target_pwm2 * 100).toFixed(1) + ' %';
            $('drive').textContent = (d.drive_pwm1 * 100).toFixed(1) + ' / ' + (d.drive_pwm2 * 100).toFixed(1) + ' %';
            $('rpm').textContent = d.rpm_raw1.toFixed(1) + ' / ' + d.rpm_raw2.toFixed(1);
            $('power').textContent = d.voltage.toFixed(2) + ' V / ' + d.current.toFixed(2) + ' A';
            $('temp').textContent = d.fet_temp + ' / ' + d.motor_temp + ' °C';
            $('brake').textContent = (d.emb_brake ? '체결' : '해제') + ' / ' + d.error;
        } else motorIds.forEach(id => { $(id).textContent = '--'; });
        const anchor = latest.anchors, range = latest.range;
        const a = !anchor ? range : !range || anchor.received_ms >= range.received_ms ? anchor : range;
        const pose = latest.pose, ctrl = latest.ctrl, quality = latest.range;
        $('anchors').textContent = fresh(a, 'p4', 1500) ? [0, 1, 2].map(i =>
            (a.mask & (1 << i)) && !(a.ageMs > 300) ? a['a' + i] : '--').join(' / ') + ' cm' : '--';
        $('pose').textContent = fresh(pose, 'p4', 1500) && pose.valid ?
            pose.distanceCm.toFixed(1) + ' cm / ' + lcdAngleDeg(pose.angleDeg).toFixed(1) + '°' : '--';
        $('p4ctrl').textContent = fresh(ctrl, 'p4', 1500) ? ctrl.state + ' / ' + ctrl.left + ' / ' + ctrl.right : '--';
        $('quality').textContent = fresh(quality, 'p4', 1500) ? quality.status : '--';
        const io = latest.i2cio;
        const ioFresh = fresh(io, 'p4', 1500);
        const ioValid = ioFresh && io.valid;
        let i2cText = 'P4 I²C 상태 수신 대기';
        if (ioValid) {
            i2cText = '정상 · IN ' + hexByte(io.inputs) + ' · OUT ' + hexByte(io.outputs);
        } else if (ioFresh) {
            i2cText = i2cErrors[io.error] || 'PCA9555 응답 없음';
            const otherAddresses = Array.from({ length: 8 }, (_, i) => i)
                .filter(i => i !== 1 && (io.addressAcks & (1 << i)))
                .map(i => hexByte(0x20 + i));
            if (otherAddresses.length) i2cText += ' · 응답한 주소 ' + otherAddresses.join(', ');
        }
        $('i2cStatus').textContent = i2cText;
        for (const [field, prefix] of [['inputs', 'i2cIn'], ['outputs', 'i2cOut']]) {
            for (let bit = 0; bit < 8; bit++) {
                const node = $(prefix + bit);
                const high = ioValid && (io[field] & (1 << bit));
                node.textContent = ioValid ? (high ? '1' : '0') : '–';
                node.className = high ? 'high' : '';
            }
        }
        const adc = latest.adc;
        const adcFresh = fresh(adc, 'p4', 1500);
        const adcValid = adcFresh && adc.valid;
        $('adcStatus').textContent = adcValid ? 'ADS1115 정상 · 128 SPS 라운드로빈' :
            adcFresh ? (adcErrors[adc.error] || 'ADS1115 응답 없음') : 'P4 ADC 상태 수신 대기';
        for (let ch = 0; ch < 4; ch++) {
            $('adcCh' + ch).textContent = adcValid ? adc['mv' + ch].toFixed(0) + ' mV' : '–';
            $('adcNorm' + ch).textContent = adcValid ? adc['norm' + ch].toFixed(2) : '–';
        }
        const gpio = latest.gpioio;
        const gpioFresh = fresh(gpio, 'p4', 1500);
        const gpioValid = gpioFresh && gpio.valid;
        $('gpioStatus').textContent = gpioFresh ?
            (gpioValid ? 'GPIO3/4/5 · 500 ms 갱신' : 'GPIO 상태 수신 · ADC GPIO20 읽기 오류') :
            'P4 GPIO/ADC 상태 수신 대기';
        for (const [id, value] of [['gpio3Value', gpio?.gpio3], ['gpio4Value', gpio?.gpio4],
            ['gpio5Value', gpio?.gpio5]]) {
            $(id).textContent = gpioFresh ? (value ? 'HIGH (1)' : 'LOW (0)') : '–';
        }
        $('adc20Value').textContent = gpioValid ? gpio.adc20Raw + ' / 4095' : '–';
        $('i2cBuzzer').textContent = '부저 OUT 7 · ON 감지 ' + buzzerOnCount + '회';
        $('count').textContent = '통합 ' + records.length + '행 · 운반차 $VCU ' + motor.length +
            '개 · P4 POSE ' + poses.length + '개 · 운반차 형식 오류 ' + bad + '개';
        $('log').textContent = records.slice(-12).map(r => '[' + (r.ms / 1000).toFixed(3) + 's ' +
            (r.origin === 'motor' ? '운반차' : 'P4') + '] ' + r.line).join('\n') || '수신 대기';
        const slider = $('chartTime');
        slider.max = (end / 1000).toFixed(3);
        slider.disabled = !records.length;
        if ($('followChart').checked) slider.value = slider.max;
        const chartEnd = Math.min(end, Number(slider.value) * 1000);
        $('chartTimeLabel').textContent = (chartEnd / 1000).toFixed(1) + '초';
        chartPose(chartEnd);
        chartMotor(chartEnd);
    }
    $('chartTime').oninput = () => { $('followChart').checked = false; render(); };
    $('followChart').onchange = render;
    buttons(); render(); setInterval(render, 500);
})(globalThis);
