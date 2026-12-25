(function (root) {
    'use strict';
    const number = '-?\\d+(?:\\.\\d+)?';
    const patterns = [
        ['range', new RegExp('UWB_RANGE: raw=(' + number + '),(' + number + '),(' + number +
            ') mask=0x([\\da-f]+) kalman=(' + number + '),(' + number + '),(' + number +
            ') valid=([01]) held=([01]) projection=(.*?) residual=(' + number + ')cm configured=([01])', 'i')],
        ['anchors', /ANCHORS,(\d+),(-?\d+),(-?\d+),(-?\d+),(-?\d+),(\d+),(\d+)(?=\s|$)/],
        ['i2cio', /(?:^|\s)I2CIO,([01]),([\da-f]{2}),([\da-f]{2})(?:,(\d+),([\da-f]{2}))?(?=\s|$)/i],
        ['adc', new RegExp('(?:^|\\s)ADC,([01]),(-?\\d+),(-?\\d+),(-?\\d+),(-?\\d+),(' +
            number + '),(' + number + '),(' + number + '),(' + number + '),(' +
            number + '),(' + number + '),(' + number + '),(' + number +
            ')(?:,(\\d+))?(?=\\s|$)', 'i')],
        ['gpioio', /(?:^|\s)GPIOIO,([01]),([01]),([01]),([01]),(-?\d+)(?=\s|$)/i],
        ['pose', new RegExp('POSE,([01]),(' + number + '),(' + number + '),(-?\\d+),(-?\\d+)(?=\\s|$)')],
        ['config', new RegExp('ANCHORCFG,(' + number + '),(' + number + '),(' + number +
            '),(' + number + '),(' + number + '),([01])(?=\\s|$)')]
    ];
    function parseLine(text, timeMs) {
        const line = text.replace(/\x1b\[[0-9;]*m/g, '');
        const events = [];
        const diagnosticAt = line.indexOf('UWB_DIAG,');
        if (diagnosticAt >= 0) {
            const fields = line.slice(diagnosticAt).trim().split(',');
            if (fields.length === 29 || fields.length === 47) {
                const values = fields.slice(1).map(Number);
                if (values.every(Number.isFinite)) {
                    const event = { type: 'diag', timeMs, source: text,
                        measurement: values[0] };
                    for (let anchor = 0; anchor < 3; anchor++) {
                        const width = fields.length === 47 ? 15 : 9;
                        const offset = 1 + anchor * width;
                        const prefix = 'a' + anchor;
                        event[prefix + 'Sts'] = values[offset];
                        event[prefix + 'Fp'] = values[offset + 1] / 100;
                        event[prefix + 'Rx'] = values[offset + 2] / 100;
                        event[prefix + 'Result'] = values[offset + 3];
                        event[prefix + 'Success'] = values[offset + 4];
                        event[prefix + 'Failure'] = values[offset + 5];
                        event[prefix + 'Timeout'] = values[offset + 6];
                        event[prefix + 'Crc'] = values[offset + 7];
                        event[prefix + 'StsError'] = values[offset + 8];
                        if (width === 15) {
                            event[prefix + 'PollRx'] = values[offset + 9];
                            event[prefix + 'ResponseTxOk'] = values[offset + 10];
                            event[prefix + 'ResponseTxFail'] = values[offset + 11];
                            event[prefix + 'FinalRx'] = values[offset + 12];
                            event[prefix + 'ResultTxOk'] = values[offset + 13];
                            event[prefix + 'ResultTxFail'] = values[offset + 14];
                        }
                    }
                    events.push(event);
                }
            }
        }
        for (const [type, pattern] of patterns) {
            const m = pattern.exec(line);
            if (!m) continue;
            const event = { type, timeMs, source: text };
            const n = i => Number(m[i]);
            if (type === 'range') {
                Object.assign(event, {
                    a0: n(1), a1: n(2), a2: n(3), mask: parseInt(m[4], 16),
                    k0: n(5), k1: n(6), k2: n(7), valid: n(8), held: n(9),
                    status: m[10], residual: n(11), configured: n(12)
                });
                const processing = /\bprocessing=(RAW)\b/.exec(line);
                if (processing) event.processing = processing[1];
            } else if (type === 'anchors') {
                Object.assign(event, { version: n(1), a0: n(2), a1: n(3), a2: n(4),
                    a3: n(5), mask: n(6), ageMs: n(7) });
            } else if (type === 'i2cio') {
                Object.assign(event, { valid: n(1), inputs: parseInt(m[2], 16),
                    outputs: parseInt(m[3], 16), error: m[4] === undefined ? 0 : n(4),
                    addressAcks: m[5] === undefined ? 0 : parseInt(m[5], 16) });
            } else if (type === 'adc') {
                Object.assign(event, { valid: n(1), raw0: n(2), raw1: n(3), raw2: n(4), raw3: n(5),
                    mv0: n(6), mv1: n(7), mv2: n(8), mv3: n(9),
                    norm0: n(10), norm1: n(11), norm2: n(12), norm3: n(13),
                    error: m[14] === undefined ? 0 : n(14) });
            } else if (type === 'gpioio') {
                Object.assign(event, { valid: n(1), gpio3: n(2), gpio4: n(3),
                    gpio5: n(4), adc20Raw: n(5) });
            } else if (type === 'pose') {
                // Firmware POSE distance is millimetres, unlike ANCHORS centimetres.
                Object.assign(event, { valid: n(1), distanceCm: n(2) / 10,
                    angleDeg: n(3), k0: n(4), k1: n(5) });
            } else {
                Object.assign(event, { baseline: n(1), d02: n(2), d12: n(3),
                    height: n(4), tagHeight: n(5), configured: n(6) });
            }
            if (Object.values(event).some(v => typeof v === 'number' && !Number.isFinite(v)))
                throw new Error('Non-finite telemetry value');
            events.push(event);
        }
        return events;
    }
    class Lines {
        constructor(onLine) { this.pending = ''; this.onLine = onLine; }
        push(chunk) {
            const parts = (this.pending + chunk).split('\n');
            this.pending = parts.pop();
            for (const line of parts) this.onLine(line.replace(/\r$/, ''));
            if (this.pending.length > 65536) throw new Error('Serial line exceeds 64 KiB');
        }
        finish() {
            if (this.pending) this.onLine(this.pending.replace(/\r$/, ''));
            this.pending = '';
        }
    }
    function issue(event) {
        if (event.type === 'range') {
            if (event.status === '2-ANCHOR ESTIMATE' ||
                event.status === '2-ANCHOR ESTIMATE EXPIRED') return event.status;
            if (event.status !== 'TAG OK') return event.status;
            if (event.held && event.valid) return 'PREVIOUS RANGES USED';
            if ((event.mask & 7) !== 7) return 'ANCHOR MISSING';
            if (!event.valid) return 'POSE INVALID';
            if (event.held) return 'PREVIOUS POSE HELD';
        }
        if (event.type === 'anchors') {
            if ((event.mask & 7) !== 7) return 'ANCHOR MISSING';
            if (event.ageMs > 300) return 'TAG TIMEOUT';
        }
        if (event.type === 'pose' && !event.valid) return 'POSE INVALID';
        return '';
    }
    const columns = ['timeMs', 'type', 'version', 'a0', 'a1', 'a2', 'a3', 'mask',
        'ageMs', 'k0', 'k1', 'k2', 'valid', 'held', 'status', 'residual',
        'distanceCm', 'angleDeg', 'baseline', 'd02', 'd12', 'height', 'tagHeight',
        'configured', 'processing', 'measurement',
        'a0Sts', 'a0Fp', 'a0Rx', 'a0Result', 'a0Success', 'a0Failure', 'a0Timeout', 'a0Crc', 'a0StsError', 'a0PollRx', 'a0ResponseTxOk', 'a0ResponseTxFail', 'a0FinalRx', 'a0ResultTxOk', 'a0ResultTxFail',
        'a1Sts', 'a1Fp', 'a1Rx', 'a1Result', 'a1Success', 'a1Failure', 'a1Timeout', 'a1Crc', 'a1StsError', 'a1PollRx', 'a1ResponseTxOk', 'a1ResponseTxFail', 'a1FinalRx', 'a1ResultTxOk', 'a1ResultTxFail',
        'a2Sts', 'a2Fp', 'a2Rx', 'a2Result', 'a2Success', 'a2Failure', 'a2Timeout', 'a2Crc', 'a2StsError', 'a2PollRx', 'a2ResponseTxOk', 'a2ResponseTxFail', 'a2FinalRx', 'a2ResultTxOk', 'a2ResultTxFail',
        'source'];
    function csvCell(value) {
        let text = value === undefined ? '' : String(value);
        if (/^[=+@-]/.test(text) && !Number.isFinite(Number(text))) text = "'" + text;
        return '"' + text.replace(/"/g, '""') + '"';
    }
    function csv(events) {
        return '\ufeff' + columns.join(',') + '\r\n' +
            events.map(e => columns.map(c => csvCell(e[c])).join(',')).join('\r\n');
    }
    function chartSeries(events, start, end) {
        const visible = events.filter(e => e.timeMs >= start && e.timeMs <= end);
        const anchorType = visible.some(e => e.type === 'anchors') ? 'anchors' : 'range';
        const anchors = visible.filter(e => e.type === anchorType);
        const ranges = visible.filter(e => e.type === 'range');
        const poses = visible.filter(e => e.type === 'pose');
        const series = [];
        for (let i = 0; i < 3; i++) {
            const points = (samples, field, allowHeld = false) => samples.map(e => ({
                timeMs: e.timeMs, value: e[field] / 100,
                valid: (!!(e.mask & (1 << i)) || (allowHeld && e.held && e.valid)) &&
                    !(e.ageMs > 300) &&
                    Number.isFinite(e[field]) && e[field] > 0
            }));
            series.push({ name: 'A' + i, axis: 'distance', anchor: i,
                dashed: false, points: points(anchors, 'a' + i) });
            series.push({ name: 'A' + i + (ranges.length && ranges.every(e => e.processing === 'RAW')
                ? ' P4 RAW' : ' Kalman'), axis: 'distance', anchor: i,
                dashed: true, points: points(ranges, 'k' + i, true) });
        }
        series.push({ name: 'TAG 거리', axis: 'distance', dashed: false,
            points: poses.map(e => ({ timeMs: e.timeMs, value: e.distanceCm / 100,
                valid: !!e.valid && Number.isFinite(e.distanceCm) && e.distanceCm >= 0 })) });
        series.push({ name: 'TAG 각도', axis: 'angle', dashed: true,
            points: poses.map(e => ({ timeMs: e.timeMs, value: e.angleDeg,
                valid: !!e.valid && Number.isFinite(e.angleDeg) &&
                    e.angleDeg >= -180 && e.angleDeg <= 180 })) });
        return series;
    }
    function nearestPoint(points, timeMs, maxDeltaMs = 600) {
        let nearest = null;
        for (const point of points) {
            if (Math.abs(point.timeMs - timeMs) <= maxDeltaMs &&
                (!nearest || Math.abs(point.timeMs - timeMs) < Math.abs(nearest.timeMs - timeMs)))
                nearest = point;
        }
        return nearest;
    }
    const api = { parseLine, Lines, issue, csv, chartSeries, nearestPoint };
    if (typeof module !== 'undefined' && module.exports) module.exports = api;
    else root.UwbMonitor = api;
})(globalThis);
