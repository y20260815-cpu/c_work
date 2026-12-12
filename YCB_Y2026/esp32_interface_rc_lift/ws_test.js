const WebSocket = require(ws);
const ws = new WebSocket(ws://localhost:9090);
  ws.on(open, () => {
    console.log(connected);
    ws.send(JSON.stringify({ op: subscribe, topic: /replay/odom, type: nav_msgs / msg / Odometry, id: sub1 }));
  });
ws.on(message, (m) => { console.log(m.toString()); });
ws.on(close, () => { console.log("closed"); });
ws.on(error, (e) => { console.error(error, e && e.toString()); });
setTimeout(() => ws.close(), 6000);
