// Capture at the window before Viser's document-level camera bindings.
// Only normalized key state crosses the socket; autorepeat never creates edges.
export function attachKeyboard(root, frame, status, config, openSocket = (url) => new WebSocket(url)) {
  const held = new Set();
  const bound = new WeakSet();
  let socket;
  let heartbeat;
  let reconnect;
  let stopped = false;
  let firstPerson = false;
  const endpoint = new URL("keyboard", root.location.href);
  endpoint.protocol = endpoint.protocol === "https:" ? "wss:" : "ws:";

  function send() {
    if (socket?.readyState === 1) {
      const keys = [...new Set([...held].map((code) => config.keys[code]))];
      socket.send(JSON.stringify({ keys }));
    }
  }

  function release() {
    held.clear();
    send();
  }

  function connect() {
    const current = openSocket(endpoint.toString());
    socket = current;
    current.onopen = () => {
      if (socket !== current || stopped) {
        current.close();
        return;
      }
      held.clear();
      status.textContent = "键盘已连接 · 松开即清零目标";
      send();
    };
    current.onmessage = (event) => {
      if (socket !== current) return;
      firstPerson = Boolean(JSON.parse(event.data).first_person);
      if (!firstPerson) frame.contentDocument?.exitPointerLock?.();
    };
    current.onclose = () => {
      firstPerson = false;
      frame.contentDocument?.exitPointerLock?.();
      if (socket !== current) {
        return;
      }
      held.clear();
      status.textContent = "键盘已断开 · 正在重连";
      if (!stopped) {
        reconnect = root.setTimeout(connect, 1000);
      }
    };
    current.onerror = () => current.close();
  }

  function editable(target) {
    return target?.isContentEditable || /^(INPUT|TEXTAREA|SELECT|BUTTON)$/.test(target?.tagName || "");
  }

  function keydown(event) {
    if (editable(event.target) || event.ctrlKey || event.metaKey || event.altKey) {
      return;
    }
    if (event.code === "Escape") {
      release();
      return;
    }
    if (!(event.code in config.keys)) {
      return;
    }
    event.preventDefault();
    event.stopImmediatePropagation();
    if (event.repeat || held.has(event.code) || socket?.readyState !== 1) {
      return;
    }
    held.add(event.code);
    send();
  }

  function keyup(event) {
    if (!held.delete(event.code)) {
      return;
    }
    event.preventDefault();
    event.stopImmediatePropagation();
    send();
  }

  function bind(window) {
    if (bound.has(window.document)) {
      return;
    }
    bound.add(window.document);
    window.addEventListener("keydown", keydown, true);
    window.addEventListener("keyup", keyup, true);
    window.addEventListener("blur", release);
    window.addEventListener("pointerdown", (event) => {
      if (!firstPerson || event.target?.tagName !== "CANVAS") return;
      event.preventDefault();
      event.stopImmediatePropagation();
      if (event.button === 0) event.target.requestPointerLock?.();
    }, true);
    window.addEventListener("pointermove", (event) => {
      if (!firstPerson || event.target?.tagName !== "CANVAS") return;
      event.stopImmediatePropagation();
    }, true);
    window.addEventListener("wheel", (event) => {
      if (!firstPerson || event.target?.tagName !== "CANVAS") return;
      event.preventDefault();
      event.stopImmediatePropagation();
    }, { capture: true, passive: false });
    window.addEventListener("mousemove", (event) => {
      if (!firstPerson || !window.document.pointerLockElement || socket?.readyState !== 1) return;
      event.preventDefault();
      event.stopImmediatePropagation();
      // One screen height spans the barrel camera's vertical FOV.
      const scale = config.mouse_fovy_rad / Math.max(window.innerHeight, 1);
      const aim_delta = [event.movementX, event.movementY].map(
        (v) => Math.max(-Math.PI, Math.min(Math.PI, -v * scale)),
      );
      const keys = [...new Set([...held].map((code) => config.keys[code]))];
      socket.send(JSON.stringify({ keys, aim_delta }));
    }, true);
    window.document.addEventListener("pointerlockchange", release);
    window.document.addEventListener("focusin", (event) => {
      if (editable(event.target)) {
        release();
      }
    });
    window.document.addEventListener("visibilitychange", () => {
      if (window.document.hidden) {
        release();
      }
    });
  }

  bind(root);
  frame.addEventListener("load", () => {
    release();
    bind(frame.contentWindow);
  });
  // The iframe may have finished loading before the configuration request.
  if (frame.contentDocument?.readyState === "complete") {
    bind(frame.contentWindow);
  }
  function start() {
    connect();
    heartbeat = root.setInterval(() => {
      send();
    }, config.heartbeat_ms);
  }

  start();
  root.addEventListener("pagehide", () => {
    stopped = true;
    release();
    root.clearInterval(heartbeat);
    root.clearTimeout(reconnect);
    socket?.close();
  });
  root.addEventListener("pageshow", (event) => {
    if (event.persisted && stopped) {
      stopped = false;
      start();
    }
  });
}

if (typeof window !== "undefined") {
  const frame = document.getElementById("viewer");
  const status = document.getElementById("connection");
  fetch("keyboard-config").then((response) => {
    if (!response.ok) {
      throw new Error("Keyboard configuration unavailable");
    }
    return response.json();
  }).then((config) => attachKeyboard(window, frame, status, config)).catch(() => {
    status.textContent = "键盘连接失败，请刷新页面";
  });
}
