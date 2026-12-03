// Rosbridge: the page's link to ROS. A WebSocket to rosbridge speaking its JSON protocol
// directly (no library, so the page works on a network without internet). It reconnects
// every 2 s when the connection drops, and advertises and subscribes everything again.
export class Rosbridge {
  constructor(url) {
    this.url = url;
    this.ws = null;
    this.subscriptions = new Map();  // topic -> { type, options, handler }
    this.advertised = new Map();     // topic -> type
    this.calls = new Map();          // service call id -> callback
    this.listeners = { open: [], close: [] };
    this.nextId = 0;
  }

  get connected() {
    return this.ws !== null && this.ws.readyState === WebSocket.OPEN;
  }

  // on("open" | "close", fn): run fn whenever the connection opens or drops
  on(event, fn) {
    this.listeners[event].push(fn);
  }

  connect() {
    this.ws = new WebSocket(this.url);
    this.ws.onopen = () => {
      this.advertised.forEach((type, topic) => this.send({ op: "advertise", topic, type }));
      this.subscriptions.forEach((s, topic) => this.sendSubscribe(topic, s));
      this.listeners.open.forEach((fn) => fn());
    };
    this.ws.onmessage = (event) => this.receive(JSON.parse(event.data));
    this.ws.onclose = () => {
      this.calls.clear();  // their replies won't come now
      this.listeners.close.forEach((fn) => fn());
      setTimeout(() => this.connect(), 2000);
    };
  }

  send(message) {
    if (this.connected) this.ws.send(JSON.stringify(message));
  }

  advertise(topic, type) {
    this.advertised.set(topic, type);
    this.send({ op: "advertise", topic, type });
  }

  publish(topic, msg) {
    this.send({ op: "publish", topic, msg });
  }

  // handler(msg) for each message. options: rosbridge's throttle_rate (ms) and queue_length.
  subscribe(topic, type, options, handler) {
    const s = { type, options, handler };
    this.subscriptions.set(topic, s);
    this.sendSubscribe(topic, s);
  }

  unsubscribe(topic) {
    if (this.subscriptions.delete(topic)) this.send({ op: "unsubscribe", topic });
  }

  // Calls a std_srvs/Trigger-style service. callback({ reached, ok, message }): reached is
  // false if the service isn't there; ok is the service's own success flag.
  callService(service, callback) {
    const id = `${service}-${++this.nextId}`;
    if (callback) this.calls.set(id, callback);
    this.send({ op: "call_service", id, service, args: {} });
  }

  sendSubscribe(topic, s) {
    this.send({ op: "subscribe", topic, type: s.type, ...s.options });
  }

  receive(message) {
    if (message.op === "publish") {
      const s = this.subscriptions.get(message.topic);
      if (s) s.handler(message.msg);
    } else if (message.op === "service_response") {
      const callback = this.calls.get(message.id);
      this.calls.delete(message.id);
      if (!callback) return;
      const reached = !!message.result;
      callback({ reached, ok: reached && !!message.values.success, message: reached ? message.values.message : "" });
    }
  }
}
