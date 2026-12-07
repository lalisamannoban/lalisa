"use strict";

const byId = (id) => document.getElementById(id);
const axes = ["x", "y", "z"];
const axisViews = {};
const switchViews = {};
const messages = {
  connected: "设备连接", disconnected: "设备断开", action_start: "手动操作",
  action_done: "操作完成", run_start: "开始工艺", step_start: "开始步骤",
  step_done: "步骤完成", pause: "边界暂停", finished: "工艺完成",
  error: "执行异常", stopped: "已发送停止", recovered: "设备已恢复", point_saved: "点位已保存",
};
const runtimeNames = {
  idle: "空闲", running: "运行中", paused: "已暂停", stopped: "已停止",
  error: "异常", finished: "已完成",
};
const faultNames = {
  1: "通道忙", 2: "设备未就绪", 3: "参数越界", 4: "故障锁存", 5: "命令格式错",
  6: "会话失效", 7: "已取消", 8: "通信超时", 9: "驱动器或夹爪异常", 10: "触发限位",
};
let after = 0;
let initial = true;
let latestRuntime = "idle";
let busy = false;
let gripLive = {};

async function api(path, data) {
  const options = data === undefined ? {} : {
    method: "POST",
    headers: {"Content-Type": "application/json"},
    body: JSON.stringify(data),
  };
  const response = await fetch("/api/" + path, options);
  const result = await response.json();
  if (!result.ok) throw new Error(result.error.message);
  return result.data;
}

function message(text, error = false) {
  const element = byId("message");
  element.textContent = text;
  element.classList.toggle("error", error);
}

function badge(element, active, yes, no, className = "on") {
  element.textContent = active ? yes : no;
  element.classList.toggle(className, active);
}

function format(value, digits = 3) {
  return typeof value === "number" ? value.toFixed(digits) : "—";
}

function renderGrip() {
  const g = gripLive;
  byId("grip-state").textContent = [
    g.init_state === undefined ? "初始化 —" : g.init_state === 5 ? "已初始化" : "未初始化",
    "夹持 " + format(g.distance_mm, 2) + " mm",
    "旋转 " + format(g.angle_deg, 1) + "°",
    g.clamp_state === 2 ? "夹持到物" : "",
    g.rotation_state === 4 ? "堵转停止" : "",
  ].filter(Boolean).join(" · ");
}

function renderStatus(status) {
  const connected = status.connected;
  const yzOnly = Boolean(status.yz_only);
  if (initial) {
    byId("backend").value = status.backend;
    initial = false;
  }
  byId("yz-only").checked = yzOnly;
  axisViews.x.article.hidden = yzOnly;
  switchViews.x.hidden = yzOnly;
  byId("gripper-card").hidden = yzOnly;
  badge(byId("connection"), connected, status.backend === "simulate" ? "仿真已连接" : "CAN 已连接", "未连接");
  badge(byId("master"), status.master_online, "在线", "离线");
  badge(byId("slave"), status.slave_online, "在线", "离线");
  const device = status.device;
  const state = byId("device-state");
  const faultLabel = device.fault ? " · " + device.fault + (faultNames[device.fault] ? " (" + faultNames[device.fault] + ")" : "") : "";
  state.textContent = device.state_name ? device.state_name + faultLabel : "—";
  state.classList.toggle("fault", device.state >= 3);
  axes.forEach((axis, index) => {
    const values = status.pose[axis] || {};
    const view = axisViews[axis];
    view.position.textContent = format(values.pos_mm) + " mm";
    badge(view.homed, Boolean(connected && device.homed_mask & (1 << index)), "已回零", "未回零");
    badge(switchViews[axis], Boolean(connected && device.sw_mask & (1 << index)),
          axis.toUpperCase() + " 触发", axis.toUpperCase() + " —", "switch-on");
  });
  gripLive = connected ? {...(status.pose.grip || {})} : {};
  renderGrip();
  latestRuntime = status.runtime.status || "idle";
  const text = [runtimeNames[latestRuntime] || latestRuntime];
  if (status.runtime.plan) text.push(status.runtime.plan);
  if (status.runtime.total !== undefined) text.push(status.runtime.next_index + "/" + status.runtime.total);
  if (status.runtime.error?.message) text.push(status.runtime.error.message);
  byId("workflow-state").textContent = text.join(" · ");
  document.querySelectorAll("[data-connected]").forEach((node) => {
    node.disabled = !connected;
  });
  byId("pause").disabled = !connected || latestRuntime !== "running";
  byId("resume").disabled = !connected || latestRuntime !== "paused";
}

function renderCatalog(catalog) {
  const workflow = byId("workflow");
  const selected = workflow.value;
  workflow.replaceChildren(...catalog.protocols.map((item) => new Option(item.title, item.id)));
  if (catalog.protocols.some((item) => item.id === selected)) workflow.value = selected;
  const rows = Object.entries(catalog.points).map(([key, point]) => {
    const row = document.createElement("tr");
    for (const value of [key, ...axes.map((axis) => format(point[axis]))]) row.insertCell().textContent = value;
    return row;
  });
  byId("points").replaceChildren(...rows);
}

function renderEvents(events) {
  const list = byId("events");
  for (const event of events) {
    const row = document.createElement("li");
    const time = document.createElement("time");
    time.textContent = new Date(event.time * 1000).toLocaleTimeString();
    row.append(time, document.createTextNode(
      [messages[event.event] || event.event, event.title || event.step || event.plan,
       event.message].filter(Boolean).join(" · ")));
    list.prepend(row);
    after = event.id;
  }
  while (list.children.length > 100) list.lastElementChild.remove();
}

async function refresh(live = false) {
  const [status, events] = await Promise.all([
    api("status" + (live ? "?live=1" : "")), api("events?after=" + after),
  ]);
  renderStatus(status);
  renderEvents(events.filter((event) => event.id > after));
}

async function invoke(path, body = {}, label = "操作完成") {
  try {
    const result = await api(path, body);
    const info = path === "action" && result.param_id !== undefined ?
      " · 参数 " + result.param_id + " = " + result.value : "";
    message(label + info);
    await refresh();
    return result;
  } catch (error) {
    message(error.message, true);
    await refresh().catch(() => {});
    return undefined;
  }
}

function onClick(id, action) {
  byId(id).addEventListener("click", action);
}

function numeric(form) {
  return Object.fromEntries(Array.from(new FormData(form), ([key, value]) => [key, Number(value)]));
}

function axisAction(article, axis, action) {
  if (action === "stop-axis") {
    invoke("stop", {ch_mask: 1 << axes.indexOf(axis)}, axis.toUpperCase() + " 轴已发送单轴停止");
    return;
  }
  const input = (key) => article.querySelector('[name="' + key + '"]');
  const values = {type: action, axis};
  const speed = input("speed");
  if (["home", "driver-home", "jog-minus", "jog-plus", "move_abs"].includes(action)) {
    if (!speed.reportValidity()) return;
    values.speed_rpm = speed.valueAsNumber;
  }
  if (action === "home" || action === "driver-home") {
    values.type = "home";
    values.mode = action === "driver-home" ? 1 : 0;
  } else if (action === "jog-minus" || action === "jog-plus") {
    const step = input("step");
    if (!step.reportValidity()) return;
    values.type = "move_rel";
    values.delta_mm = step.valueAsNumber * (action === "jog-minus" ? -1 : 1);
    values.flags = action === "jog-plus" ? 1 : 0;
  } else if (action === "move_abs") {
    const target = input("target");
    if (!target.reportValidity()) return;
    values.target_mm = target.valueAsNumber;
    values.flags = 1;
  } else if (["enable", "disable", "alarm"].includes(action)) {
    values.type = "enable";
    values.action = {enable: 1, disable: 0, alarm: 2}[action];
  } else if (["get_motion", "set_motion"].includes(action)) {
    const param = input("param");
    if (!param.reportValidity()) return;
    values.param_id = param.valueAsNumber;
    if (action === "set_motion") {
      const value = input("value");
      if (!value.reportValidity()) return;
      values.value = value.valueAsNumber;
      values.save_eeprom = Number(input("save").checked);
    }
  }
  invoke("action", values);
}

for (const axis of axes) {
  const article = byId("axis-template").content.firstElementChild.cloneNode(true);
  article.querySelector(".axis-name").textContent = axis.toUpperCase() + " 轴";
  axisViews[axis] = {article, position: article.querySelector(".position"), homed: article.querySelector(".homed")};
  article.querySelectorAll("button").forEach((button) => {
    button.dataset.connected = "";
    button.disabled = true;
    button.addEventListener("click", () => axisAction(article, axis, button.dataset.axisAction));
  });
  byId("axes").append(article);
  const indicator = document.createElement("span");
  indicator.className = "badge";
  indicator.textContent = axis.toUpperCase() + " —";
  byId("switches").append(indicator);
  switchViews[axis] = indicator;
}

const workflowRequest = () => ({id: byId("workflow").value});
const previewLines = (step, indent = "") => {
  if (step.type === "parallel") {
    return [indent + "[并行] " + step.title, ...step.actions.flatMap((child) => previewLines(child, indent + "  "))];
  }
  return [indent + step.title + "  " + (step.frame || ("等待 " + step.seconds + " s"))];
};

onClick("connect", async () => {
  const result = await invoke("connect", {backend: byId("backend").value}, "设备已连接");
  if (!result) return;
  try {
    renderCatalog(await api("catalog"));
    if (!result.yz_only && result.slave_online && result.device.state < 2) {
      const stall = await api("action", {type: "grip_get_param", param_id: 5});
      byId("stall-stop").checked = Boolean(stall.value);
    }
  } catch (error) {
    message(error.message, true);
  }
});
byId("yz-only").addEventListener("change", async (event) => {
  const checked = event.target.checked;
  if (!(await invoke("mode", {yz_only: checked}, checked ? "已切换为仅调 Y/Z 模式" : "已恢复整机模式"))) {
    event.target.checked = !checked;
  }
});
onClick("disconnect", () => invoke("disconnect", {}, "设备已断开"));
onClick("stop", () => invoke("stop", {}, "已收到急停确认"));
onClick("recover", () => invoke("recover", {}, "设备已恢复"));
onClick("preview", async () => {
  const result = await invoke("workflow/preview", workflowRequest(), "预览已更新");
  if (result) {
    const field = byId("plan");
    field.textContent = result.steps.flatMap((step) => previewLines(step)).join("\n");
    field.hidden = false;
  }
});
onClick("preflight", () => invoke("workflow/preflight", workflowRequest(), "预检通过"));
onClick("run", () => invoke("workflow/run", workflowRequest(), "工艺已提交"));
onClick("pause", () => invoke("workflow/pause", {}, "将在当前步骤完成后暂停"));
onClick("resume", () => invoke("workflow/resume", {}, "已提交续跑"));
onClick("flow-stop", () => invoke("workflow/stop", {}, "已收到停止确认"));

document.querySelectorAll("[data-command]").forEach((button) => {
  button.addEventListener("click", () => invoke("action", {type: button.dataset.command}));
});
byId("stall-stop").addEventListener("change", async (event) => {
  const checked = event.target.checked;
  if (!(await invoke("action", {type: "grip_set_param", param_id: 5, value: Number(checked)}))) {
    event.target.checked = !checked;
  }
});

for (const [label, color] of Object.entries({
  熄灭: [0, 0, 0], 暖白: [85, 70, 46], 蓝色: [0, 25, 85], 绿色: [0, 85, 20], 红色: [85, 0, 0],
})) {
  const button = document.createElement("button");
  button.textContent = label;
  button.addEventListener("click", () => {
    ["r", "g", "b"].forEach((key, index) => { byId("led").elements[key].value = color[index]; });
  });
  byId("presets").append(button);
}

function onSubmit(id, action) {
  byId(id).addEventListener("submit", (event) => {
    event.preventDefault();
    action(event.currentTarget, event.submitter);
  });
}
onSubmit("led", (form) => invoke("action", {type: "led_set", ...numeric(form)}));
onSubmit("clamp", (form) => invoke("action", {type: "grip_clamp", ...numeric(form)}));
onSubmit("rotate", (form, submitter) =>
  invoke("action", {type: "grip_rotate_" + (submitter?.value || "abs"), ...numeric(form)}));
onSubmit("grip-params", (form, submitter) => {
  const data = numeric(form);
  const op = submitter?.value || "get";
  if (op === "get") delete data.value;
  invoke("action", {type: "grip_" + op + "_param", ...data});
});
onSubmit("teach", async (form) => {
  if (await invoke("points", {name: form.elements.name.value}, "点位已保存")) renderCatalog(await api("catalog"));
});

document.querySelectorAll("[data-connected]").forEach((node) => { node.disabled = true; });
api("catalog").then(renderCatalog).catch((error) => message(error.message, true));
async function poll() {
  if (busy) return;
  busy = true;
  try {
    await refresh(latestRuntime !== "running");
  } catch (error) {
    message(error.message, true);
  } finally {
    busy = false;
  }
}
poll();
setInterval(poll, 900);
