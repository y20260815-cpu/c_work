(function () {
    'use strict';
    const $ = id => document.getElementById(id);
    const core = UwbMonitor, limit = 100000;
    let port = null, reader = null, stopped = false, running = null, connecting = false;
    let events = [], raw = [], issues = [], first = performance.now(), lastRx = 0;
    let latest = {}, mode = 'idle', importing = false, full = false, rawBytes = 0;
    const maxBytes = 20 * 1024 * 1024;
    const colors = ['#66dfce', '#ffd17c', '#9eb6ff'];
    const canvas = document.createElement('canvas');
    canvas.setAttribute('aria-label', 'A0 A1 A2 및 A2 기준 TAG 거리 0~10m, TAG 각도 -180~180도 통합 그래프');
    $('charts').append(canvas);
    const tooltip = document.createElement('div');
    tooltip.className = 'chart-tooltip'; tooltip.hidden = true;
    tooltip.setAttribute('role', 'tooltip');
    $('charts').append(tooltip);
    let hover = null, chartState = null;
    let pausedEnd = null;
    for (const id of ['show-a0', 'show-a1', 'show-a2', 'show-distance', 'show-angle'])
        $(id).addEventListener('change', render);
    function setChartPaused(end) {
        pausedEnd = end;
        $('pause-chart').textContent = end === null ? '그래프 일시정지' : '그래프 재개';
        $('pause-chart').setAttribute('aria-pressed', String(end !== null));
        $('pause-status').textContent = end === null ? '그래프 갱신 중' :
            '그래프 정지 · ' + (end / 1000).toFixed(2) + 's 기준 · 데이터 기록 계속';
    }
    $('pause-chart').onclick = () => {
        setChartPaused(pausedEnd === null ? (chartState ? chartState.end : 0) : null);
        hover = null; tooltip.hidden = true;
        render();
    };
    canvas.addEventListener('pointermove', event => {
        const rect = canvas.getBoundingClientRect();
        hover = { x: (event.clientX - rect.left) * canvas.clientWidth / rect.width,
            y: (event.clientY - rect.top) * canvas.clientHeight / rect.height };
        if (chartState) plot(canvas, chartState.end);
    });
    canvas.addEventListener('pointerleave', () => {
        hover = null; tooltip.hidden = true;
        if (chartState) plot(canvas, chartState.end);
    });
    function fail(error) { $('error').textContent = error.message || String(error); }
    function reset() {
        events = []; raw = []; issues = []; latest = {}; rawBytes = 0; full = false;
        first = performance.now(); lastRx = 0;
        hover = null; tooltip.hidden = true;
        setChartPaused(null);
        $('issues').replaceChildren(); $('error').textContent = '';
        for (let i = 0; i < 3; i++) $('a' + i).textContent = '--';
        $('pose').textContent = '투영 위치: --'; $('quality').textContent = '판정: --';
        $('config').textContent = '설치 치수: 미수신';
    }
    function buttons() {
        $('connect').disabled = !!port || importing || connecting;
        $('disconnect').disabled = !reader || stopped;
        $('import').disabled = !!port || importing || connecting;
        $('clear').disabled = importing;
    }
    function showIssue(e) {
        const tr = document.createElement('tr');
        for (const value of [(e.timeMs / 1000).toFixed(2), e.type, core.issue(e), e.residual ?? '--']) {
            const td = document.createElement('td'); td.textContent = value; tr.append(td);
        }
        $('issues').prepend(tr);
        if ($('issues').children.length > 200) $('issues').lastChild.remove();
    }
    function addLine(line, timeMs) {
        if (!line) return;
        const parsed = core.parseLine(line, timeMs);
        const bytes = new TextEncoder().encode(line).length + 1;
        if (raw.length >= limit || events.length + parsed.length > limit || rawBytes + bytes > maxBytes) {
            full = true;
            throw new Error('기록 한도에 도달했습니다. CSV/로그 저장 후 초기화하여 다시 연결하세요.');
        }
        raw.push(line); rawBytes += bytes;
        for (const e of parsed) {
            events.push(e); latest[e.type] = e;
            const reason = core.issue(e);
            if (reason) {
                issues.push(e);
                if (!importing) showIssue(e);
            }
        }
    }
    async function disconnect() {
        stopped = true; buttons();
        if (reader) await reader.cancel();
        if (running) await running;
    }
    async function consume() {
        const lines = new core.Lines(line => addLine(line, performance.now() - first));
        const decoder = new TextDecoder();
        let clean = false;
        try {
            reader = port.readable.getReader(); buttons();
            while (!stopped) {
                const result = await reader.read();
                if (result.done) { clean = true; break; }
                lastRx = performance.now();
                lines.push(decoder.decode(result.value, { stream: true }));
            }
            if (clean && !full) { lines.push(decoder.decode()); lines.finish(); }
        } catch (error) {
            fail(error);
        } finally {
            if (reader) reader.releaseLock();
            reader = null;
            try { await port.close(); } catch (error) { fail(error); }
            port = null; running = null;
            $('status').textContent = full ? '기록 한도 도달 · 수집 중단' : '연결 종료 · 기록 유지';
            buttons(); render();
        }
    }
    $('connect').onclick = async () => {
        connecting = true; buttons();
        try {
            if (!navigator.serial) throw new Error('Web Serial 미지원: Chrome/Edge의 localhost 또는 보안 컨텍스트에서 여세요.');
            if (full) throw new Error('기록을 저장하고 초기화한 뒤 다시 연결하세요.');
            const selected = await navigator.serial.requestPort();
            await selected.open({ baudRate: 115200 });
            // Separate sessions instead of joining discontinuous clock domains.
            if (raw.length) {
                await selected.close();
                throw new Error('기존 기록을 먼저 저장하고 초기화한 뒤 연결하세요.');
            }
            port = selected; mode = 'live'; stopped = false; first = performance.now();
            $('error').textContent = ''; $('status').textContent = '시리얼 수신 중 · 읽기 전용';
            running = consume(); buttons();
        } catch (error) { fail(error); }
        finally { connecting = false; buttons(); }
    };
    $('disconnect').onclick = () => disconnect().catch(fail);
    $('clear').onclick = () => {
        if (!raw.length || window.confirm('저장하지 않은 기록을 삭제할까요?')) {
            reset(); render();
        }
    };
    function download(name, content, type) {
        const url = URL.createObjectURL(new Blob([content], { type }));
        const a = document.createElement('a'); a.href = url; a.download = name; a.click();
        setTimeout(() => URL.revokeObjectURL(url), 1000);
    }
    const stamp = () => new Date().toISOString().replace(/[:.]/g, '-');
    $('csv').onclick = () => download('uwb_live_' + stamp() + '.csv', core.csv(events), 'text/csv;charset=utf-8');
    $('raw').onclick = () => download('uwb_live_' + stamp() + '.log', raw.join('\n'), 'text/plain;charset=utf-8');
    $('import').onchange = async event => {
        const file = event.target.files[0];
        if (!file) return;
        try {
            if (file.size > maxBytes) throw new Error('로그 파일은 20MiB 이하여야 합니다.');
            if (raw.length && !window.confirm('현재 기록을 지우고 로그를 불러올까요?')) return;
            importing = true; buttons(); reset(); mode = 'file';
            let time = 0, offset = 0, previousBoot = null;
            const lines = (await file.text()).split(/\r?\n/);
            for (const line of lines) {
                const boot = /\b[IEWD] \((\d+)\)/.exec(line);
                if (boot) {
                    const tick = Number(boot[1]);
                    if (previousBoot !== null && tick < previousBoot) offset = time + 1 - tick;
                    time = Math.max(time, tick + offset); previousBoot = tick;
                } else if (/POSE,/.test(line)) time += 100;
                addLine(line, time);
            }
            // Normalize to the start of recognized telemetry.
            const start = events.length ? events[0].timeMs : 0;
            for (const e of events) e.timeMs -= start;
            $('issues').replaceChildren();
            for (const e of issues.slice(-200)) showIssue(e);
            $('status').textContent = '로그 파일: ' + file.name + ' · 근사 시간축';
            if (!events.length) throw new Error('지원하는 ANCHORS / UWB_RANGE / POSE / ANCHORCFG 데이터가 없습니다.');
        } catch (error) {
            $('status').textContent = '로그 불러오기 중단 · 오류 확인';
            fail(error);
        }
        finally { importing = false; buttons(); render(); event.target.value = ''; }
    };
    function plot(canvas, end) {
        const width = canvas.clientWidth || 600, height = 340, ratio = window.devicePixelRatio || 1;
        canvas.width = width * ratio; canvas.height = height * ratio;
        const ctx = canvas.getContext('2d'); ctx.scale(ratio, ratio);
        const start = Math.max(0, end - 60000);
        const left = 48, right = width - 54, top = 28, bottom = 302;
        const x = t => left + (t - start) / 60000 * (right - left);
        const y = v => bottom - v / 10 * (bottom - top);
        const angleY = v => bottom - (v + 180) / 360 * (bottom - top);
        ctx.font = '12px system-ui'; ctx.lineWidth = 1;
        ctx.fillStyle = '#acbfd4'; ctx.fillText('거리(m)', 4, 16);
        ctx.fillText('각도(°)', right + 4, 16);
        for (let i = 0; i <= 10; i++) {
            ctx.strokeStyle = '#35465b'; ctx.beginPath(); ctx.moveTo(left, y(i)); ctx.lineTo(right, y(i)); ctx.stroke();
            ctx.fillStyle = '#acbfd4'; ctx.fillText(String(i), 12, y(i) + 4);
        }
        for (const angle of [-180, -90, 0, 90, 180])
            ctx.fillText(String(angle), right + 6, angleY(angle) + 4);
        ctx.strokeStyle = '#ffffff'; ctx.lineWidth = 0.5;
        for (let tick = Math.ceil(start / 1000) * 1000; tick <= start + 60000; tick += 1000) {
            ctx.beginPath(); ctx.moveTo(x(tick), top); ctx.lineTo(x(tick), bottom); ctx.stroke();
        }
        ctx.save(); ctx.beginPath(); ctx.rect(left, top, right - left, bottom - top); ctx.clip();
        for (const e of issues) if (e.timeMs >= start && e.timeMs <= end) {
            ctx.strokeStyle = '#ff777744'; ctx.beginPath(); ctx.moveTo(x(e.timeMs), top); ctx.lineTo(x(e.timeMs), bottom); ctx.stroke();
        }
        const series = core.chartSeries(events, start, end).filter(line =>
            $(line.anchor !== undefined ? 'show-a' + line.anchor :
                line.axis === 'angle' ? 'show-angle' : 'show-distance').checked);
        chartState = { end };
        let clipped = 0;
        for (const line of series) {
            ctx.strokeStyle = line.anchor !== undefined ? colors[line.anchor] :
                line.axis === 'angle' ? '#f5a3ff' : '#ffffff';
            ctx.setLineDash(line.dashed ? [5, 4] : []);
            ctx.lineWidth = line.anchor !== undefined ? (line.dashed ? 1 : 1.8) : 2.5;
            ctx.beginPath();
            let previous = null;
            for (const p of line.points) {
                if (!p.valid) { previous = null; continue; }
                if (line.axis === 'distance' && (p.value < 0 || p.value > 10)) clipped++;
                const py = line.axis === 'angle' ? angleY(p.value) : y(p.value);
                const wrap = previous && line.axis === 'angle' && Math.abs(p.value - previous.value) > 180;
                if (previous === null || p.timeMs - previous.timeMs > 1200 || wrap)
                    ctx.moveTo(x(p.timeMs), py);
                else ctx.lineTo(x(p.timeMs), py);
                previous = p;
            }
            ctx.stroke();
        }
        ctx.restore();
        tooltip.hidden = true;
        if (hover && hover.x >= left && hover.x <= right && hover.y >= top && hover.y <= bottom) {
            const timeMs = start + (hover.x - left) / (right - left) * 60000;
            ctx.strokeStyle = '#e5edf8'; ctx.lineWidth = 1; ctx.setLineDash([3, 3]);
            ctx.beginPath(); ctx.moveTo(hover.x, top); ctx.lineTo(hover.x, bottom); ctx.stroke();
            tooltip.replaceChildren();
            const title = document.createElement('strong');
            title.textContent = (timeMs / 1000).toFixed(2) + ' s';
            tooltip.append(title);
            for (const line of series) {
                const p = core.nearestPoint(line.points, timeMs);
                const row = document.createElement('div');
                row.style.color = line.anchor !== undefined ? colors[line.anchor] :
                    line.axis === 'angle' ? '#f5a3ff' : '#ffffff';
                const value = !p ? '미수신' : !p.valid ? '무효/오래됨' :
                    p.value.toFixed(line.axis === 'angle' ? 1 : 2) + (line.axis === 'angle' ? '°' : ' m');
                row.textContent = line.name + ': ' + value + (p ?
                    ' (' + (p.timeMs / 1000).toFixed(2) + 's, Δ' +
                    ((p.timeMs - timeMs) / 1000).toFixed(2) + 's)' : '');
                tooltip.append(row);
            }
            tooltip.hidden = false;
            const offsetY = canvas.offsetTop;
            tooltip.style.left = Math.max(0, Math.min(hover.x + 12, width - tooltip.offsetWidth)) + 'px';
            tooltip.style.top = (offsetY + Math.max(0, Math.min(hover.y + 12,
                height - tooltip.offsetHeight))) + 'px';
        }
        $('chart-note').textContent = clipped ? '0~10m 범위 밖 유효 거리 표본 ' + clipped +
            '개는 그래프 경계에서 잘립니다. 원본 로그/CSV 값은 유지됩니다.' : '';
        ctx.setLineDash([]); ctx.fillStyle = '#acbfd4';
        ctx.fillText((start / 1000).toFixed(1) + ' s', left, 328);
        ctx.fillText(((start + 60000) / 1000).toFixed(1) + ' s', Math.max(left, right - 65), 328);
    }
    function render() {
        const now = performance.now();
        const end = mode === 'live' && port ? now - first : events.length ? events[events.length - 1].timeMs : 0;
        const a = latest.anchors || latest.range;
        if (a) for (let i = 0; i < 3; i++) {
            const stale = end - a.timeMs > 1000 || a.ageMs > 300;
            $('a' + i).textContent = !stale && (a.mask & (1 << i)) ? a['a' + i] + ' cm' : '-- (미수신/오래됨)';
        }
        const p = latest.pose, r = latest.range, c = latest.config;
        if (p) $('pose').textContent = 'TAG 거리/각도: ' +
            (p.valid && end - p.timeMs <= 1000 ? p.distanceCm.toFixed(1) + ' cm / ' + p.angleDeg + '°' : '무효/오래됨');
        if (r) $('quality').textContent = '판정: ' + r.status + ' · 잔차 ' + r.residual +
            ' cm' + (r.held ? ' · 이전 거리 대치' : '') +
            (r.processing === 'RAW' ? ' · RAW (필터/비율 보정 없음)' : '') +
            (end - r.timeMs > 1500 ? ' (진단 오래됨)' : '');
        else $('quality').textContent = '판정: UWB_RANGE 진단 미수신 · USB 출력 경로/로그를 확인하세요.';
        if (c) $('config').textContent = '설치 치수: A0-A1=' + c.baseline + ', A0-A2=' + c.d02 +
            ', A1-A2=' + c.d12 + ', A2 높이=' + c.height + ', TAG 상대높이=' + c.tagHeight + ' cm · 저장확인=' + c.configured;
        $('counts').textContent = '원본 ' + raw.length + '행 · 해석 ' + events.length + '개 · 오류/유지 이벤트 ' + issues.length +
            '개' + (port && (!lastRx || now - lastRx > 1500) ? ' · 수신 대기/중단' : '');
        const samples = events.filter(e => e.type === 'anchors');
        $('stats').textContent = [0, 1, 2].map(i => {
            const values = samples.filter(e => (e.mask & (1 << i)) && e.ageMs <= 300).map(e => e['a' + i]);
            if (!values.length) return 'A' + i + ': 통계 없음';
            const min = values.reduce((a, b) => Math.min(a, b)), max = values.reduce((a, b) => Math.max(a, b));
            const avg = values.reduce((a, b) => a + b, 0) / values.length;
            return 'A' + i + ': ' + min + '~' + max + ' cm / 평균 ' + avg.toFixed(1) + ' (n=' + values.length + ')';
        }).join(' · ');
        plot(canvas, pausedEnd === null ? end : pausedEnd);
    }
    buttons(); render(); setInterval(render, 500);
})();
