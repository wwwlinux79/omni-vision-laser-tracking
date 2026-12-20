"use strict";

const joystick = document.querySelector("#joystick");
const turns = [...document.querySelectorAll("[data-yaw]")];
const routes = [...document.querySelectorAll("[data-mode]")];
const durations = [...document.querySelectorAll("[data-duration]")];
const stopButton = document.querySelector("#stop");
const connection = document.querySelector("#connection");
const activityTitle = document.querySelector("#activity-title");
const activityDetail = document.querySelector("#activity-detail");

const client = Array.from(crypto.getRandomValues(new Uint32Array(3)), word => word.toString(16)).join("-");
const routeNames = {
  static: "静态追踪",
  moving: "移动追踪",
  forward: "直行后追踪",
  left: "直行 + 左移后追踪",
  right: "直行 + 右移后追踪",
};
const arrowAxes = {ArrowUp: [0, 1], ArrowDown: [0, -1], ArrowLeft: [-1, 0], ArrowRight: [1, 0]};
const motion = {x: 0, y: 0, yaw: 0};
const AXIS_SNAP = 0.14;
const AXIS_BLEND = 0.20;

let state = {mode: "idle", revision: -1, owned: false, notice: ""};
let online = false;
let active = null;
let trackingRevision = null;
let sendingDrive = false;
let checkingStatus = false;
let starting = false;
let releasing = false;
let stopping = false;
let hasConnected = false;
let message = "";

function tracking(mode) {
  return Object.hasOwn(routeNames, mode);
}

function manualAvailable() {
  return online && !starting && !releasing && !stopping &&
    (state.mode === "idle" || (state.mode === "manual" && state.owned));
}

function directionName() {
  if (motion.yaw) return motion.yaw > 0 ? "顺时针旋转" : "逆时针旋转";
  const longitudinal = Math.abs(motion.y) > 0.08 ? (motion.y > 0 ? "前进" : "后退") : "";
  const lateral = Math.abs(motion.x) > 0.08 ? (motion.x > 0 ? "右移" : "左移") : "";
  return [longitudinal, lateral].filter(Boolean).join(" · ") || "摇杆居中";
}

function render() {
  connection.dataset.online = online;
  connection.textContent = online ? "网页已连接" : (hasConnected ? "连接中断" : "连接中");
  const manual = manualAvailable();
  joystick.setAttribute("aria-disabled", String(!manual));
  joystick.dataset.active = Boolean(active?.element === joystick);
  for (const turn of turns) {
    turn.disabled = !manual;
    turn.dataset.active = Boolean(active?.element === turn);
  }
  for (const route of routes) {
    route.disabled = !online || Boolean(active) || starting || releasing || stopping || state.mode !== "idle";
    route.dataset.active = String(state.mode === route.dataset.mode);
  }
  stopButton.disabled = stopping || (!online && state.mode === "idle");

  if (stopping || state.mode === "stopping") {
    activityTitle.textContent = "正在停车";
  } else if (!online) {
    activityTitle.textContent = hasConnected ? "连接中断" : "正在连接";
  } else if (starting) {
    activityTitle.textContent = "正在启动追踪";
  } else if (tracking(state.mode)) {
    activityTitle.textContent = routeNames[state.mode];
  } else if (active) {
    activityTitle.textContent = directionName();
  } else {
    activityTitle.textContent = state.mode === "manual" && !state.owned ? "另一台设备正在驾驶" : "待命";
  }
  activityDetail.textContent = message || state.notice ||
    (tracking(state.mode) ? "追踪运行中，可随时停止" : "");
}

function applyState(next) {
  online = true;
  hasConnected = true;
  const restarted = next.instance !== state.instance;
  if (restarted || next.revision >= state.revision) {
    const timingChanged = next.forwardSeconds !== state.forwardSeconds ||
      next.strafeSeconds !== state.strafeSeconds;
    state = next;
    if (active && (restarted || active.revision !== state.revision)) clearInput();
    if (restarted || trackingRevision !== state.revision || !tracking(state.mode)) trackingRevision = null;
    if (timingChanged) {
      for (const label of durations) {
        const side = label.dataset.duration;
        const strafe = side === "forward" ? "" :
          " · " + (side === "left" ? "左移" : "右移") + " " + state.strafeSeconds + " 秒";
        label.textContent = "直行 " + state.forwardSeconds + " 秒" + strafe;
      }
    }
  }
  render();
}

async function request(path, options = {}) {
  const controller = new AbortController();
  const timeout = setTimeout(() => controller.abort(), 900);
  try {
    const result = await fetch(path, {...options, signal: controller.signal});
    const data = await result.json();
    if (!result.ok) {
      const error = new Error(data.error || "指令发送失败");
      error.status = result.status;
      throw error;
    }
    return data;
  } finally {
    clearTimeout(timeout);
  }
}

async function command(action, data = {}, keepalive = false) {
  const result = await request("/api/command", {
    method: "POST",
    headers: {"Content-Type": "application/json"},
    body: JSON.stringify({action, client, instance: state.instance, revision: state.revision, ...data}),
    keepalive,
  });
  applyState(result);
  return result;
}

function showError(error) {
  if (error.status) {
    message = error.message;
  } else {
    online = false;
    message = "请检查手机与树莓派的 Wi‑Fi 连接";
    clearInput();
    trackingRevision = null;
  }
  render();
}

function setStick(x, y) {
  const travel = joystick.clientWidth * 0.305;
  joystick.style.setProperty("--stick-x", (x * travel) + "px");
  joystick.style.setProperty("--stick-y", (-y * travel) + "px");
}

function steer(event) {
  const box = joystick.getBoundingClientRect();
  const travel = box.width * 0.305;
  const x = (event.clientX - box.left - box.width / 2) / travel;
  const y = (box.top + box.height / 2 - event.clientY) / travel;
  const length = Math.hypot(x, y);
  const throttle = Math.max(0, (Math.min(length, 1) - 0.12) / 0.88);
  const dominant = Math.max(Math.abs(x), Math.abs(y));
  const mix = dominant ? Math.min(Math.abs(x), Math.abs(y)) / dominant : 0;
  const diagonal = Math.max(0, Math.min(1, (mix - AXIS_SNAP) / AXIS_BLEND));
  const steerX = Math.abs(x) < Math.abs(y) ? x * diagonal : x;
  const steerY = Math.abs(y) < Math.abs(x) ? y * diagonal : y;
  const steerLength = Math.hypot(steerX, steerY);
  motion.x = steerLength ? steerX / steerLength * throttle : 0;
  motion.y = steerLength ? steerY / steerLength * throttle : 0;
  setStick(x / Math.max(1, length), y / Math.max(1, length));
  render();
}

async function sendDrive() {
  if (!active || sendingDrive) return;
  const input = active;
  sendingDrive = true;
  try {
    await command("drive", {...motion, revision: input.revision});
  } catch (error) {
    if (active === input) {
      clearInput();
      showError(error);
    }
  } finally {
    sendingDrive = false;
  }
}

function beginInput(element, input) {
  if (!manualAvailable() || active || document.hidden) return false;
  message = "";
  active = {element, revision: state.revision, ...input};
  return true;
}

function clearInput() {
  const old = active;
  active = null;
  Object.assign(motion, {x: 0, y: 0, yaw: 0});
  setStick(0, 0);
  if (old?.pointerId != null && old.element.hasPointerCapture(old.pointerId)) {
    old.element.releasePointerCapture(old.pointerId);
  }
  return old;
}

async function releaseInput() {
  const old = clearInput();
  if (!old) return;
  releasing = true;
  render();
  try {
    await command("release", {revision: old.revision}, true);
  } catch (error) {
    if (error.status !== 409) showError(error);
  } finally {
    releasing = false;
    render();
  }
}

for (const element of [joystick, ...turns]) {
  element.addEventListener("pointerdown", event => {
    if (event.button !== 0 || !beginInput(element, {pointerId: event.pointerId})) return;
    event.preventDefault();
    element.setPointerCapture(event.pointerId);
    if (element === joystick) steer(event);
    else motion.yaw = Number(element.dataset.yaw);
    render();
    sendDrive();
  });

  for (const type of ["pointerup", "pointercancel", "lostpointercapture"]) {
    element.addEventListener(type, event => {
      if (event.pointerId === active?.pointerId) releaseInput();
    });
  }

  element.addEventListener("keydown", event => {
    const axes = element === joystick ? arrowAxes[event.key] : null;
    const rotationKey = element !== joystick && (event.key === " " || event.key === "Enter");
    if (!axes && !rotationKey) return;
    event.preventDefault();
    if (event.repeat || !beginInput(element, {key: event.key})) return;
    if (axes) {
      [motion.x, motion.y] = axes;
      setStick(...axes);
    } else {
      motion.yaw = Number(element.dataset.yaw);
    }
    render();
    sendDrive();
  });
  element.addEventListener("blur", () => {
    if (active?.element === element && active.key) releaseInput();
  });
}

joystick.addEventListener("pointermove", event => {
  if (active?.element === joystick && active.pointerId === event.pointerId) steer(event);
});
window.addEventListener("keyup", event => {
  if (active?.key === event.key) releaseInput();
});
window.addEventListener("blur", releaseInput);

async function stop() {
  if (stopping) return;
  clearInput();
  trackingRevision = null;
  stopping = true;
  message = "";
  render();
  try {
    await command("stop", {}, true);
  } catch (error) {
    showError(error);
  } finally {
    stopping = false;
    render();
  }
}

stopButton.addEventListener("click", stop);
for (const route of routes) {
  route.addEventListener("click", async () => {
    if (route.disabled) return;
    starting = true;
    message = "";
    render();
    try {
      const result = await command("track", {mode: route.dataset.mode});
      if (!document.hidden && !stopping && result.instance === state.instance &&
          result.revision === state.revision && state.owned) {
        trackingRevision = result.revision;
      }
    } catch (error) {
      showError(error);
    } finally {
      starting = false;
      render();
    }
  });
}

function leaveControls() {
  if (starting || trackingRevision !== null) stop();
  else releaseInput();
}
document.addEventListener("visibilitychange", () => {
  if (document.hidden) leaveControls();
  else refreshStatus();
});
window.addEventListener("pagehide", leaveControls);

async function refreshStatus() {
  if (checkingStatus || document.hidden) return;
  checkingStatus = true;
  try {
    if (trackingRevision !== null) {
      await command("keepalive", {revision: trackingRevision});
    } else {
      const result = await request("/api/status", {headers: {"X-Controller": client}});
      if (!online) message = "";
      applyState(result);
    }
  } catch (error) {
    if (error.status === 409) trackingRevision = null;
    else showError(error);
  } finally {
    checkingStatus = false;
  }
}

setInterval(sendDrive, 80);
setInterval(refreshStatus, 400);
refreshStatus();
