const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const assert = require('node:assert/strict');

const html = fs.readFileSync(path.join(__dirname, '..', 'main', 'ota_upload.html'), 'utf8');
const code = html.match(/<script>([\s\S]*?)<\/script>/)[1];

function page() {
    const elements = {
        form: { addEventListener(name, callback) { this.submit = callback; } },
        upload: { disabled: false },
        status: { textContent: '' },
        progress: { value: 0 },
        token: { value: '0123' },
        file: { files: [{ name: 'esp32p4_controller.bin', size: 1000 }] }
    };
    const requests = [];
    class Request {
        constructor() { this.headers = {}; requests.push(this); this.upload = {}; }
        open(method, url) { this.method = method; this.url = url; }
        setRequestHeader(name, value) { this.headers[name] = value; }
        send(body) { this.body = body; }
    }
    vm.runInNewContext(code, {
        document: { getElementById(id) { return elements[id]; } },
        XMLHttpRequest: Request
    });
    return {
        elements, requests,
        submit() { elements.form.submit({ preventDefault() {} }); }
    };
}

for (const token of ['', 'wrong', '123', '12345', '12ab', '0123456789abcdef0123456789abcdef']) {
    const p = page();
    p.elements.token.value = token;
    p.submit();
    assert.equal(p.requests.length, 0, 'Invalid codes must not send a firmware image');
    assert.equal(p.elements.upload.disabled, false);
}
for (const token of ['0000', '0123', '9999']) {
    const p = page();
    p.elements.token.value = token;
    p.submit();
    assert.equal(p.requests.length, 1);
    assert.equal(p.requests[0].headers['X-OTA-Token'], token);
}
{
    const p = page();
    p.elements.file.files = [];
    p.submit();
    assert.equal(p.requests.length, 0);
}
{
    const p = page();
    p.submit();
    const request = p.requests[0];
    assert.equal(request.method, 'POST');
    assert.equal(request.url, '/update');
    assert.equal(request.headers['Content-Type'], 'application/octet-stream');
    assert.equal(request.headers['X-OTA-Token'], p.elements.token.value);
    assert.equal(request.body, p.elements.file.files[0], 'Send raw firmware, not multipart data');
    assert.equal(p.elements.upload.disabled, true);
    p.submit();
    assert.equal(p.requests.length, 1, 'Prevent duplicate uploads while one is in progress');
    request.upload.onprogress({ lengthComputable: true, loaded: 50, total: 100 });
    assert.equal(p.elements.progress.value, 50);
    request.status = 200;
    request.onload();
    assert.equal(p.elements.progress.value, 100);
    assert.match(p.elements.status.textContent, /재시작/);
    assert.equal(p.elements.upload.disabled, true);
}
for (const failure of ['http', 'network', 'timeout']) {
    const p = page();
    p.submit();
    const request = p.requests[0];
    if (failure === 'http') {
        request.status = 400;
        request.responseText = 'Invalid firmware';
        request.onload();
        assert.match(p.elements.status.textContent, /Invalid firmware/);
    } else if (failure === 'network') request.onerror();
    else request.ontimeout();
    assert.equal(p.elements.upload.disabled, false, 'Failures must permit retry');
    assert.ok(p.elements.status.textContent.length > 0);
}
console.log('OTA browser upload: validation, raw upload, progress, completion and retries passed.');
