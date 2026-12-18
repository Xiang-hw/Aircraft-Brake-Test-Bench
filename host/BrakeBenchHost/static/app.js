(() => {
  const $ = (id) => document.getElementById(id);

  // 推杆标称速度（已核实：行程 10 mm，速度 4 mm/s，工作制 10% -> 冷却 9 倍）
  const ACT_SPEED_MM_PER_S = 4.0;
  const ACT_COOL_RATIO = 9;

  // 全局状态
  let currentState = {};
  let uiLinkMode = "serial"; // "serial" | "ble"
  let bleDeviceMap = {};     // address -> name
  let chartData = [];
  let chartWindowSec = 30;
  let simFaultState = { ESTOP: 0, NFAULT: 0, BLD_ALM: 0, WDI_STOP: 0 };
  let simScenarioTimer = null;
  let toastTimer = null;

  // 单路称重标定向导状态
  let calWizardBusy = false;

  // 滑块节流
  let bldPwmDebounce = null;
  let brakeDebounce = null;

  // ---------------- 中文映射字典 ----------------
  const STATE_CN = {
    OFFLINE: "未连接",
    CONNECTING: "连接中",
    INIT: "初始化",
    DISARMED: "已撤能待命",
    ARMED: "已使能运行",
    FAULT_LATCHED: "故障锁存",
  };

  const MODE_CN = {
    BARE_SIM: "裸板仿真",
    V2_HW: "V2真实底板",
    UNKNOWN: "未知模式",
    OFFLINE: "未连接",
  };

  const ACT_MOTION_CN = {
    STOP: "已停止",
    DEADTIME: "换向死区",
    EXT: "正在伸出",
    RET: "正在缩回",
  };

  const FAULT_CN = {
    NONE: "无",
    ACT_NFAULT: "电源/看门狗/过流",
    ESTOP: "实体急停触发",
    BLD_ALM: "飞轮驱动报警",
    ARM_LOST: "硬件许可丢失",
    ARM_VERIFY: "使能锁存失败",
    SESSION_TIMEOUT: "上位机心跳超时",
  };

  function translateFaults(raw) {
    if (!raw || raw === "NONE") return "无";
    return raw
      .split("|")
      .map((code) => FAULT_CN[code] || code)
      .join(" | ");
  }

  function sleep(ms) {
    return new Promise((resolve) => setTimeout(resolve, ms));
  }

  function showToast(msg) {
    const el = $("toast");
    el.textContent = msg;
    el.classList.add("show");
    clearTimeout(toastTimer);
    toastTimer = setTimeout(() => el.classList.remove("show"), 3000);
  }

  async function apiPost(path, body = {}) {
    try {
      const res = await fetch(path, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(body),
      });
      const data = await res.json();
      if (!res.ok || data.ok === false) {
        showToast(data.msg || "操作失败");
      }
      return data;
    } catch (e) {
      showToast("后端服务连接失败");
      return { ok: false };
    }
  }

  async function sendCmd(cmd) {
    return apiPost("/api/cmd", { cmd });
  }

  // ---------------- 推杆行程 <-> 时长/冷却换算 ----------------
  function getActStrokeParams() {
    const mm = Math.max(0.2, Math.min(10.0, Number($("sldActStroke").value) || 2.0));
    const runMs = Math.round((mm / ACT_SPEED_MM_PER_S) * 1000);
    const coolMs = runMs * ACT_COOL_RATIO;
    return { mm, runMs, coolMs };
  }

  function updateActStrokeUI() {
    const { mm, runMs, coolMs } = getActStrokeParams();
    $("actStrokeText").textContent = `${mm.toFixed(1)} mm`;
    $("actCalcRunText").textContent = `${runMs} ms`;
    $("actCalcCoolText").textContent = `${(coolMs / 1000).toFixed(1)} s`;
  }

  // ---------------- 串口与日志列表 ----------------
  async function refreshPorts() {
    try {
      const res = await fetch("/api/ports");
      const data = await res.json();
      const sel = $("portSelect");
      const prev = sel.value;
      sel.innerHTML = "";
      if (!data.ports || data.ports.length === 0) {
        const opt = document.createElement("option");
        opt.value = "";
        opt.textContent = "未检测到串口";
        sel.appendChild(opt);
        return;
      }
      data.ports.forEach((p) => {
        const opt = document.createElement("option");
        opt.value = p.device;
        opt.textContent = `${p.device} · ${p.description}`;
        sel.appendChild(opt);
      });
      if (prev && [...sel.options].some((o) => o.value === prev)) {
        sel.value = prev;
      } else {
        const ch343 = data.ports.find((p) => /CH343|USB|Serial/i.test(p.description));
        if (ch343) sel.value = ch343.device;
      }
    } catch (_) {}
  }

  async function scanBleDevices() {
    const btn = $("btnScanBle");
    btn.disabled = true;
    btn.textContent = "扫描中...";
    try {
      const res = await fetch("/api/ble/scan");
      const data = await res.json();
      const sel = $("bleSelect");
      sel.innerHTML = "";
      bleDeviceMap = {};
      if (!res.ok || !data.ok) {
        showToast(data.msg || "蓝牙扫描失败");
        const opt = document.createElement("option");
        opt.value = "";
        opt.textContent = "扫描失败，请确认蓝牙已开";
        sel.appendChild(opt);
        return;
      }
      const list = data.devices || [];
      if (list.length === 0) {
        const opt = document.createElement("option");
        opt.value = "";
        opt.textContent = "未发现附近蓝牙设备";
        sel.appendChild(opt);
        showToast("未扫到附近蓝牙设备，请确认 ESP32 已上电");
        return;
      }
      list.forEach((d) => {
        bleDeviceMap[d.address] = d.name;
        const opt = document.createElement("option");
        opt.value = d.address;
        const tag = d.is_bench ? "★ " : "";
        opt.textContent = `${tag}${d.name} (${d.rssi} dBm)`;
        sel.appendChild(opt);
      });
      const bench = list.find((d) => d.is_bench);
      if (bench) {
        sel.value = bench.address;
        showToast(`已发现台架蓝牙：${bench.name}`);
      } else {
        showToast(`共发现 ${list.length} 个蓝牙设备`);
      }
    } catch (_) {
      showToast("蓝牙扫描请求异常");
    } finally {
      btn.disabled = Boolean(currentState.connected);
      btn.textContent = "扫描蓝牙";
    }
  }

  function setUiLinkMode(mode) {
    uiLinkMode = mode;
    $("btnLinkUsb").classList.toggle("active", mode === "serial");
    $("btnLinkBle").classList.toggle("active", mode === "ble");
    $("usbConnGroup").classList.toggle("hidden", mode !== "serial");
    $("bleConnGroup").classList.toggle("hidden", mode !== "ble");
  }

  async function refreshLogs() {
    try {
      const res = await fetch("/api/logs");
      const data = await res.json();
      const box = $("logFilesList");
      box.innerHTML = "";
      if (!data.files || data.files.length === 0) {
        box.innerHTML = '<div class="muted">暂无已保存的试验或标定 CSV 文件</div>';
        return;
      }
      data.files.forEach((f) => {
        const div = document.createElement("div");
        div.className = "log-file-item";
        div.innerHTML = `<span class="mono-val">${f.name}</span><span class="muted">${f.size_kb} KB</span>`;
        div.title = f.path;
        box.appendChild(div);
      });
    } catch (_) {}
  }

  // ---------------- 原始终端渲染 ----------------
  function appendLog(entry) {
    const box = $("terminalLog");
    const line = document.createElement("div");
    line.className = "term-line";
    const dirClass =
      entry.dir === "TX" ? "term-tx" :
      entry.dir === "SYS" ? "term-sys" :
      entry.dir === "ERR" ? "term-err" : "term-rx";
    const dirLabel =
      entry.dir === "TX" ? "发送" :
      entry.dir === "SYS" ? "系统" :
      entry.dir === "ERR" ? "错误" : "接收";
    line.innerHTML = `<span class="term-ts">${entry.ts.slice(11)}</span><span class="${dirClass}">[${dirLabel}] ${escapeHtml(entry.text)}</span>`;
    box.appendChild(line);
    while (box.childElementCount > 200) {
      box.removeChild(box.firstChild);
    }
    box.scrollTop = box.scrollHeight;
  }

  function escapeHtml(s) {
    return String(s).replace(/&/g, "&amp;").replace(/</g, "&lt;").replace(/>/g, "&gt;");
  }

  // ---------------- UI 状态渲染 ----------------
  function setLed(id, status) {
    const el = $(id);
    el.classList.remove("ok", "bad");
    if (status === "ok") el.classList.add("ok");
    if (status === "bad") el.classList.add("bad");
  }

  function renderState(s) {
    currentState = Object.assign({}, currentState, s);
    const connected = Boolean(currentState.connected);
    const benchState = currentState.bench_state || "OFFLINE";
    const isArmed = connected && benchState === "ARMED";
    const isFault = connected && benchState === "FAULT_LATCHED";
    const isBareSim = currentState.mode === "BARE_SIM";

    // 顶栏状态（USB / BLE 双通道）
    $("connDot").classList.toggle("online", connected);
    const activeTransport = currentState.transport || "none";
    if (connected && (activeTransport === "serial" || activeTransport === "ble")) {
      setUiLinkMode(activeTransport);
    }
    $("btnLinkUsb").disabled = connected;
    $("btnLinkBle").disabled = connected;
    $("btnConnect").classList.toggle("hidden", connected);
    $("btnConnectBle").classList.toggle("hidden", connected);
    $("btnDisconnect").classList.toggle("hidden", !connected);
    $("portSelect").disabled = connected;
    $("bleSelect").disabled = connected;
    $("btnRefreshPorts").disabled = connected;
    $("btnScanBle").disabled = connected;
    $("btnResetMcu").disabled = !(connected && activeTransport === "serial");

    $("fwBadge").textContent = `固件: ${currentState.fw_version && currentState.fw_version !== "unknown" ? currentState.fw_version : "--"}`;
    const linkEl = $("linkBadge");
    linkEl.textContent =
      activeTransport === "ble" ? "链路: 蓝牙无线" :
      activeTransport === "serial" ? `链路: USB(${currentState.port || ""})` : "链路: 未连接";
    linkEl.className = "chip " + (activeTransport === "ble" ? "chip-ok" : activeTransport === "serial" ? "chip-ok" : "chip-muted");

    const modeEl = $("modeBadge");
    modeEl.textContent = `模式: ${connected ? (MODE_CN[currentState.mode] || currentState.mode) : "未连接"}`;
    modeEl.className = "chip " + (isBareSim ? "chip-warn" : connected ? "chip-ok" : "chip-muted");

    // 录制徽标
    const rec = Boolean(currentState.recording);
    $("recBadge").textContent = rec ? `● 录制中 (${currentState.rec_rows || 0} 行)` : "未录制";
    $("recBadge").className = "chip " + (rec ? "chip-danger" : "chip-muted");
    $("btnRecStart").classList.toggle("hidden", rec);
    $("btnRecStop").classList.toggle("hidden", !rec);
    $("btnRecStart").disabled = !connected;
    $("recStatusText").textContent = rec
      ? `正在写入 ${currentState.rec_trial_id} · 已录 ${currentState.rec_rows || 0} 行`
      : currentState.rec_path
        ? `最近保存: ${currentState.rec_path}`
        : "尚未录制";

    // 看门狗耗时条
    const loopMs = (currentState.max_loop_us || 0) / 1000;
    $("wdtText").textContent = `${loopMs.toFixed(1)} ms`;
    const wdtPct = Math.min(100, (loopMs / 200) * 100);
    const wdtBar = $("wdtBar");
    wdtBar.style.width = `${wdtPct}%`;
    wdtBar.className = "progress-fill" + (loopMs > 120 ? " danger" : loopMs > 60 ? " warn" : "");

    // 状态机大徽标（全中文）
    const pill = $("statePill");
    pill.textContent = STATE_CN[benchState] || benchState;
    pill.className = "state-pill " + (
      !connected ? "state-offline" :
      benchState === "ARMED" ? "state-armed" :
      benchState === "FAULT_LATCHED" ? "state-fault" : "state-disarmed"
    );

    // 故障条（全中文翻译）
    const hasFault = currentState.faults && currentState.faults !== "NONE";
    $("faultBanner").classList.toggle("hidden", !hasFault);
    $("faultText").textContent = translateFaults(currentState.faults);

    // 4 颗硬件保护指示灯
    setLed("ledArmed", !connected ? "" : currentState.hw_armed ? "ok" : "");
    setLed("ledNfault", !connected ? "" : currentState.nfault ? "bad" : "ok");
    setLed("ledEstop", !connected ? "" : currentState.estop ? "bad" : "ok");
    setLed("ledBldAlm", !connected ? "" : currentState.bld_alm ? "bad" : "ok");

    // 安全操作按钮
    $("btnArm").disabled = !connected || isArmed || isFault;
    $("btnStop").disabled = !connected;
    $("btnClearFault").disabled = !connected || (!isFault && !hasFault);
    $("btnSetTimeout").disabled = !connected;

    // BLD 控制
    const bldRunning = Boolean(currentState.bld_en) || (currentState.bld_pwm || 0) > 0;
    const dirCn = currentState.bld_dir === "REV" ? "反转" : "正转";
    $("bldMeta").textContent = `${currentState.bld_en ? "运行中" : "停止"} · ${dirCn} · ${currentState.bld_pwm || 0}%`;
    $("bldPwmVal").textContent = `${currentState.bld_pwm || 0}%`;
    if (document.activeElement !== $("sldBldPwm")) {
      $("sldBldPwm").value = currentState.bld_pwm || 0;
    }
    $("btnBldEnOn").disabled = !isArmed;
    $("btnBldEnOff").disabled = !connected;
    $("btnBldFwd").disabled = !connected || bldRunning;
    $("btnBldRev").disabled = !connected || bldRunning;
    $("sldBldPwm").disabled = !isArmed;
    document.querySelectorAll("[data-bld-pwm]").forEach((b) => (b.disabled = !isArmed));
    $("btnBldBrk").disabled = !isArmed;
    $("btnBldBrk").textContent = `电机快停: ${currentState.bld_brk ? "开" : "关"}`;

    // 机轮电刹
    const brakePct = currentState.brake_pct || 0;
    const brakeUs = currentState.brake_us || 1000 + brakePct * 10;
    $("brakeMeta").textContent = `${brakeUs} µs (${brakePct}%)`;
    $("brakeVal").textContent = `${brakePct}%`;
    if (document.activeElement !== $("sldBrake")) {
      $("sldBrake").value = brakePct;
    }
    $("sldBrake").disabled = !isArmed;
    document.querySelectorAll("[data-brake]").forEach((b) => (b.disabled = !isArmed));

    // 电动推杆与冷却倒计时
    const coolMs = currentState.act_cool_rem_ms || 0;
    const actMotion = currentState.act_motion || "STOP";
    $("actMeta").textContent = ACT_MOTION_CN[actMotion] || actMotion;
    $("actMeta").className = "chip " + (actMotion === "STOP" ? "chip-muted" : "chip-ok");
    $("btnActExt").disabled = !isArmed || actMotion !== "STOP" || coolMs > 0;
    $("btnActRet").disabled = !isArmed || actMotion !== "STOP" || coolMs > 0;
    $("btnActStop").disabled = !connected;
    $("actCoolText").textContent = coolMs > 0 ? `冷却锁定中 ${(coolMs / 1000).toFixed(1)} s` : "已就绪 (0.0 s)";
    $("actCoolBar").style.width = `${Math.min(100, (coolMs / 22500) * 100)}%`;

    // 3 块 KPI 数值卡（单路推杆测力版）
    $("valRpm").textContent = Number(currentState.rpm || 0).toFixed(1);
    $("valEncCnt").textContent = String(currentState.enc_cnt || 0);

    const cal = currentState.cal || {};
    const pushOk = Boolean(currentState.f_push_ok);
    $("kpiPushTag").textContent = pushOk ? "数据有效" : "待标定 / 无数据";
    $("kpiPushTag").className = "chip " + (pushOk ? "chip-ok" : "chip-muted");
    $("valPush").textContent = pushOk ? Number(currentState.f_push_n).toFixed(2) : "--";
    $("valPushRaw").textContent = String(currentState.f_push_raw || 0);
    $("valPushTare").textContent = String(cal.push_tare ?? 0);

    const tOk = Boolean(currentState.temp_ok);
    $("kpiTempTag").textContent = tOk ? "数据有效" : "无有效数据";
    $("kpiTempTag").className = "chip " + (tOk ? "chip-ok" : "chip-muted");
    $("valTemp").textContent = tOk ? Number(currentState.temp_c).toFixed(1) : "--";
    $("valTempRise").textContent = tOk ? `${Number(currentState.temp_rise_c).toFixed(1)} ℃` : "--";
    $("valTempMax").textContent = tOk ? `${Number(currentState.temp_max_c).toFixed(1)} ℃` : "--";

    // NVS 标定汇总（单路 J61）
    const scaleVal = Number(cal.push_scale ?? 1);
    $("calSummaryText").textContent =
      `已存 NVS (J61)：零点=${cal.push_tare ?? 0} | 比例=${scaleVal.toFixed(2)} 原码/N | 状态=${cal.push_cal ? "已标定" : "未标定"}`;

    ["btnWizardTare", "btnWizardCal", "btnRefreshRaw",
     "btnTarePush", "btnResetStats", "btnCalPush", "btnSendRaw"].forEach((id) => {
      $(id).disabled = !connected || calWizardBusy;
    });

    // 裸板仿真控件
    const simEnable = connected && isBareSim;
    $("btnSimScenario").disabled = !simEnable;
    document.querySelectorAll("[data-sim-toggle]").forEach((b) => (b.disabled = !simEnable));
    ["btnSimRpm", "btnSimRpmOff", "btnSimHxPush", "btnSimHxPushOff",
     "btnSimTemp", "btnSimTempOff"]
      .forEach((id) => ($(id).disabled = !simEnable));
  }

  // ---------------- 单路推杆力传感器两步称重标定（J61） ----------------
  const G_STD = 9.80665;

  function updateCalWeightNewtonPreview() {
    const massG = Number($("inpCalMassG").value) || 0;
    const forceN = (massG / 1000) * G_STD;
    $("calWeightNewtonText").textContent = massG > 0 ? `≈ ${forceN.toFixed(2)} N` : "请输入正数";
  }

  async function doPushTareWithSync() {
    if (!currentState.connected) return showToast("请先连接设备");
    calWizardBusy = true;
    renderState({});
    try {
      await sendCmd("TARE PUSH");
      await sleep(160);
      await sendCmd("CAL_SHOW");
      await sleep(120);
      await sendCmd("STATUS");
      await sleep(220);
      const tare = (currentState.cal && currentState.cal.push_tare !== undefined)
        ? currentState.cal.push_tare
        : (currentState.f_push_raw || 0);
      showToast(`推杆力空载清零完成（零点原码 = ${tare}）`);
    } finally {
      calWizardBusy = false;
      renderState({});
    }
  }

  async function runSinglePushWeightCal() {
    if (!currentState.connected) return showToast("请先连接设备");
    const massG = Number($("inpCalMassG").value);
    if (!Number.isFinite(massG) || massG <= 0) {
      return showToast("请输入大于 0 的已知重物质量（单位：克 g）");
    }
    const forceN = (massG / 1000) * G_STD;

    calWizardBusy = true;
    renderState({});
    try {
      await sendCmd("CAL_SHOW");
      await sleep(140);
      await sendCmd("STATUS");
      await sleep(260);

      const tare = Number((currentState.cal && currentState.cal.push_tare) ?? 0);
      const rawLoaded = Number(currentState.f_push_raw ?? 0);
      const delta = rawLoaded - tare;

      if (Math.abs(delta) < 500) {
        showToast(`原码变化量过小（Δ=${delta}），请先确认已放上重物且受力在中心凸台上！`);
        return;
      }

      const scale = delta / forceN;
      const scaleStr = scale.toFixed(2);
      $("inpScalePush").value = scaleStr;

      await sendCmd(`CAL PUSH ${scaleStr}`);
      await sleep(160);
      await sendCmd("CAL_SHOW");
      await sleep(120);
      await sendCmd("STATUS");
      await sleep(200);

      $("singleCalResultTitle").textContent = `标定成功并写入 NVS：scale = ${scaleStr} 原码/N`;
      $("singleCalResultDetail").textContent =
        `空载零点=${tare} · 加载原码=${rawLoaded} · 净变化 Δ=${delta >= 0 ? "+" : ""}${delta} · 标准力=${forceN.toFixed(2)} N (${massG} g)`;
      $("singleCalResultBox").classList.remove("hidden");
      showToast(`推杆力标定完成（${scaleStr} 原码/N），已存入 NVS！`);
    } finally {
      calWizardBusy = false;
      renderState({});
    }
  }

  // ---------------- Canvas 实时三通道曲线 ----------------
  function pushTelemetryPoint(p) {
    const nowSec = Date.now() / 1000;
    chartData.push({
      t: nowSec,
      rpm: Number(p.rpm || 0),
      push: Number(p.f_push_n || 0),
      pushOk: Boolean(p.f_push_ok),
      temp: Number(p.temp_c || 0),
      tempOk: Boolean(p.temp_ok),
    });
    const cutoff = nowSec - 65;
    while (chartData.length > 0 && chartData[0].t < cutoff) {
      chartData.shift();
    }
    drawChart();
  }

  function drawChart() {
    const canvas = $("telemetryCanvas");
    if (!canvas) return;
    const dpr = window.devicePixelRatio || 1;
    const rect = canvas.getBoundingClientRect();
    if (rect.width <= 0 || rect.height <= 0) return;

    const targetW = Math.round(rect.width * dpr);
    const targetH = Math.round(rect.height * dpr);
    if (canvas.width !== targetW || canvas.height !== targetH) {
      canvas.width = targetW;
      canvas.height = targetH;
    }

    const ctx = canvas.getContext("2d");
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    const W = rect.width;
    const H = rect.height;
    const padL = 52;
    const padR = 50;
    const padT = 18;
    const padB = 26;
    const plotW = W - padL - padR;
    const plotH = H - padT - padB;

    ctx.fillStyle = "#090f19";
    ctx.fillRect(0, 0, W, H);

    ctx.strokeStyle = "#18253a";
    ctx.lineWidth = 1;
    for (let i = 0; i <= 4; i++) {
      const y = padT + (plotH * i) / 4;
      ctx.beginPath();
      ctx.moveTo(padL, y);
      ctx.lineTo(W - padR, y);
      ctx.stroke();
    }
    for (let i = 0; i <= 6; i++) {
      const x = padL + (plotW * i) / 6;
      ctx.beginPath();
      ctx.moveTo(x, padT);
      ctx.lineTo(x, H - padB);
      ctx.stroke();
    }

    const nowSec = chartData.length > 0 ? chartData[chartData.length - 1].t : Date.now() / 1000;
    const tMin = nowSec - chartWindowSec;
    const visible = chartData.filter((d) => d.t >= tMin);

    let maxRpm = 300;
    let maxAux = 100;
    visible.forEach((d) => {
      if (Math.abs(d.rpm) * 1.15 > maxRpm) maxRpm = Math.ceil((Math.abs(d.rpm) * 1.15) / 100) * 100;
      if (d.pushOk && Math.abs(d.push) * 1.15 > maxAux) maxAux = Math.ceil((Math.abs(d.push) * 1.15) / 20) * 20;
      if (d.tempOk && d.temp * 1.15 > maxAux) maxAux = Math.ceil((d.temp * 1.15) / 20) * 20;
    });

    ctx.font = "11px Consolas, monospace";
    for (let i = 0; i <= 4; i++) {
      const y = padT + (plotH * i) / 4;
      const rpmTick = Math.round(maxRpm * (1 - i / 4));
      const auxTick = Math.round(maxAux * (1 - i / 4));
      ctx.fillStyle = "#38bdf8";
      ctx.textAlign = "right";
      ctx.fillText(String(rpmTick), padL - 6, y + 4);
      ctx.fillStyle = "#94a3b8";
      ctx.textAlign = "left";
      ctx.fillText(String(auxTick), W - padR + 6, y + 4);
    }

    ctx.fillStyle = "#64748b";
    ctx.textAlign = "center";
    for (let i = 0; i <= 6; i++) {
      const x = padL + (plotW * i) / 6;
      const secAgo = Math.round(chartWindowSec * (1 - i / 6));
      ctx.fillText(secAgo === 0 ? "当前" : `-${secAgo}s`, x, H - 8);
    }

    ctx.fillStyle = "#38bdf8";
    ctx.textAlign = "left";
    ctx.fillText("RPM", 6, 12);
    ctx.fillStyle = "#94a3b8";
    ctx.textAlign = "right";
    ctx.fillText("N / ℃", W - 6, 12);

    if (visible.length < 2) {
      ctx.fillStyle = "#475569";
      ctx.textAlign = "center";
      ctx.font = "12px Microsoft YaHei, sans-serif";
      ctx.fillText("连接串口后实时绘制遥测曲线...", W / 2, H / 2);
      return;
    }

    const drawSeries = (getter, okGetter, maxVal, color, dashed = false) => {
      ctx.save();
      ctx.strokeStyle = color;
      ctx.lineWidth = 2;
      if (dashed) ctx.setLineDash([5, 4]);
      ctx.beginPath();
      let started = false;
      for (const d of visible) {
        if (okGetter && !okGetter(d)) {
          started = false;
          continue;
        }
        const x = padL + ((d.t - tMin) / chartWindowSec) * plotW;
        const val = Math.max(0, Math.min(maxVal, getter(d)));
        const y = padT + (1 - val / maxVal) * plotH;
        if (!started) {
          ctx.moveTo(x, y);
          started = true;
        } else {
          ctx.lineTo(x, y);
        }
      }
      ctx.stroke();
      ctx.restore();
    };

    if ($("chkCurveRpm").checked) drawSeries((d) => Math.abs(d.rpm), null, maxRpm, "#38bdf8");
    if ($("chkCurvePush").checked) drawSeries((d) => d.push, (d) => d.pushOk, maxAux, "#10b981");
    if ($("chkCurveTemp").checked) drawSeries((d) => d.temp, (d) => d.tempOk, maxAux, "#fb923c");
  }

  // ---------------- 一键模拟着陆制动演练 ----------------
  async function runLandingSimScenario() {
    if (simScenarioTimer) {
      clearInterval(simScenarioTimer);
      simScenarioTimer = null;
      $("btnSimScenario").textContent = "▶ 一键模拟完整着陆制动过程 (12s)";
      showToast("已中止仿真演练");
      return;
    }
    showToast("开始 12 秒着陆制动仿真演练...");
    $("btnSimScenario").textContent = "■ 停止仿真演练";

    await sendCmd("SIM HX PUSH 10000");
    await sendCmd("TARE PUSH");
    await sendCmd("CAL PUSH 100");
    await sendCmd("TEMP_RESET");
    await sendCmd("ARM");

    let step = 0;
    let rpm = 0;
    let pushN = 0;
    let tempC = 26.0;

    simScenarioTimer = setInterval(async () => {
      step += 1;
      if (step <= 6) {
        rpm = step * 400;
        pushN = 0;
        if (step === 1) {
          await sendCmd("BLD EN 1");
          await sendCmd("BLD PWM 40");
        }
      } else if (step <= 10) {
        rpm = 2400 - (step - 6) * 20;
        pushN = (step - 6) * 20;
      } else if (step <= 20) {
        if (step === 11) {
          await sendCmd("BLD EN 0");
          await sendCmd("BRAKE 70");
        }
        rpm = Math.max(0, 2320 - (step - 10) * 235);
        pushN = 80 + (Math.random() - 0.5) * 3;
        tempC += rpm > 0 ? 4.2 : 0.4;
      } else if (step <= 24) {
        if (step === 21) {
          await sendCmd("BRAKE 0");
        }
        rpm = 0;
        pushN = Math.max(0, pushN - 25);
        tempC = Math.max(26.0, tempC - 0.8);
      } else {
        clearInterval(simScenarioTimer);
        simScenarioTimer = null;
        $("btnSimScenario").textContent = "▶ 一键模拟完整着陆制动过程 (12s)";
        await sendCmd("DISARM");
        showToast("12 秒着陆制动仿真完成！");
        return;
      }

      const rawPush = Math.round(10000 + pushN * 100);
      await sendCmd(`SIM RPM ${rpm.toFixed(1)}`);
      await sendCmd(`SIM HX PUSH ${rawPush}`);
      await sendCmd(`SIM TEMP ${tempC.toFixed(1)}`);
    }, 500);
  }

  // ---------------- 事件绑定 ----------------
  function bindEvents() {
    $("btnLinkUsb").addEventListener("click", () => setUiLinkMode("serial"));
    $("btnLinkBle").addEventListener("click", () => {
      setUiLinkMode("ble");
      if (Object.keys(bleDeviceMap).length === 0) {
        scanBleDevices();
      }
    });
    $("btnRefreshPorts").addEventListener("click", refreshPorts);
    $("btnScanBle").addEventListener("click", scanBleDevices);
    $("btnConnect").addEventListener("click", async () => {
      const port = $("portSelect").value;
      if (!port) return showToast("请先选择有效串口");
      const res = await apiPost("/api/connect", { port, baud: 115200, stream_period_ms: 100 });
      if (res.ok) showToast(`已连接串口 ${port}`);
    });
    $("btnConnectBle").addEventListener("click", async () => {
      const address = $("bleSelect").value;
      if (!address) return showToast("请先扫描并选择 ESP32-BrakeBench 蓝牙设备");
      const btn = $("btnConnectBle");
      btn.disabled = true;
      btn.textContent = "连接中...";
      const name = bleDeviceMap[address] || "";
      const res = await apiPost("/api/connect_ble", { address, name, stream_period_ms: 100 });
      btn.textContent = "连接蓝牙";
      btn.disabled = Boolean(currentState.connected);
      if (res.ok) showToast(`已通过蓝牙连接 ${name || address}`);
    });
    $("btnDisconnect").addEventListener("click", () => {
      apiPost("/api/disconnect");
    });
    $("btnResetMcu").addEventListener("click", () => apiPost("/api/reset"));
    $("chkHeartbeat").addEventListener("change", (e) => apiPost("/api/heartbeat", { enabled: e.target.checked }));

    // 安全区
    $("btnArm").addEventListener("click", () => sendCmd("ARM"));
    $("btnStop").addEventListener("click", () => {
      sendCmd("DISARM");
    });
    $("btnClearFault").addEventListener("click", () => sendCmd("CLEAR_FAULT"));
    $("btnSetTimeout").addEventListener("click", () => sendCmd(`TIMEOUT ${$("inpTimeout").value}`));

    // BLD
    $("btnBldEnOn").addEventListener("click", () => sendCmd("BLD EN 1"));
    $("btnBldEnOff").addEventListener("click", () => sendCmd("BLD EN 0"));
    $("btnBldFwd").addEventListener("click", () => sendCmd("BLD DIR 0"));
    $("btnBldRev").addEventListener("click", () => sendCmd("BLD DIR 1"));
    $("btnBldBrk").addEventListener("click", () => sendCmd(`BLD BRK ${currentState.bld_brk ? 0 : 1}`));
    $("sldBldPwm").addEventListener("input", (e) => {
      $("bldPwmVal").textContent = `${e.target.value}%`;
      clearTimeout(bldPwmDebounce);
      bldPwmDebounce = setTimeout(() => sendCmd(`BLD PWM ${e.target.value}`), 70);
    });
    document.querySelectorAll("[data-bld-pwm]").forEach((btn) => {
      btn.addEventListener("click", () => sendCmd(`BLD PWM ${btn.dataset.bldPwm}`));
    });

    // 电刹
    $("sldBrake").addEventListener("input", (e) => {
      const v = Number(e.target.value);
      $("brakeVal").textContent = `${v}%`;
      $("brakeMeta").textContent = `${1000 + v * 10} µs (${v}%)`;
      clearTimeout(brakeDebounce);
      brakeDebounce = setTimeout(() => sendCmd(`BRAKE ${v}`), 70);
    });
    document.querySelectorAll("[data-brake]").forEach((btn) => {
      btn.addEventListener("click", () => sendCmd(`BRAKE ${btn.dataset.brake}`));
    });

    // 推杆行程滑块 & 快捷行程
    $("sldActStroke").addEventListener("input", updateActStrokeUI);
    document.querySelectorAll("[data-act-stroke]").forEach((btn) => {
      btn.addEventListener("click", () => {
        $("sldActStroke").value = btn.dataset.actStroke;
        updateActStrokeUI();
      });
    });
    $("btnActExt").addEventListener("click", () => {
      const { runMs } = getActStrokeParams();
      sendCmd(`ACT EXT ${runMs}`);
    });
    $("btnActRet").addEventListener("click", () => {
      const { runMs } = getActStrokeParams();
      sendCmd(`ACT RET ${runMs}`);
    });
    $("btnActStop").addEventListener("click", () => {
      sendCmd("ACT STOP");
    });

    // 曲线控制
    $("selChartWindow").addEventListener("change", (e) => {
      chartWindowSec = Number(e.target.value);
      drawChart();
    });
    $("btnClearChart").addEventListener("click", () => {
      chartData = [];
      drawChart();
    });
    ["chkCurveRpm", "chkCurvePush", "chkCurveTemp"].forEach((id) => {
      $(id).addEventListener("change", drawChart);
    });

    // Tabs 切换
    document.querySelectorAll(".tab-btn").forEach((btn) => {
      btn.addEventListener("click", () => {
        document.querySelectorAll(".tab-btn").forEach((b) => b.classList.remove("active"));
        document.querySelectorAll(".tab-pane").forEach((p) => p.classList.remove("active"));
        btn.classList.add("active");
        $(btn.dataset.tab).classList.add("active");
      });
    });

    // 试验录制
    $("btnRecStart").addEventListener("click", async () => {
      const res = await apiPost("/api/record/start", {
        trial_id: $("inpTrialId").value,
        wiring_ver: $("inpWiringVer").value,
        notes: $("inpNotes").value,
      });
      if (res.ok) {
        showToast("已开始录制试验日志 CSV");
        refreshLogs();
      }
    });
    $("btnRecStop").addEventListener("click", async () => {
      const res = await apiPost("/api/record/stop");
      if (res.ok) {
        showToast("试验日志已保存");
        refreshLogs();
      }
    });
    $("btnRefreshLogs").addEventListener("click", refreshLogs);

    // 单路推杆力标定（J61）
    $("inpCalMassG").addEventListener("input", updateCalWeightNewtonPreview);
    $("btnWizardTare").addEventListener("click", doPushTareWithSync);
    $("btnWizardCal").addEventListener("click", runSinglePushWeightCal);
    $("btnRefreshRaw").addEventListener("click", async () => {
      await sendCmd("STATUS");
      showToast("已刷新传感器实时原码");
    });
    $("btnTarePush").addEventListener("click", doPushTareWithSync);
    $("btnResetStats").addEventListener("click", async () => {
      await sendCmd("ENC_RESET");
      await sendCmd("TEMP_RESET");
      showToast("编码器计数与胎温基线已重置");
    });
    $("btnCalPush").addEventListener("click", async () => {
      await sendCmd(`CAL PUSH ${$("inpScalePush").value}`);
      await sleep(150);
      await sendCmd("CAL_SHOW");
      await sleep(100);
      await sendCmd("STATUS");
      showToast("已保存推杆比例系数到 NVS");
    });

    // 裸板仿真区
    $("btnSimScenario").addEventListener("click", runLandingSimScenario);
    document.querySelectorAll("[data-sim-toggle]").forEach((btn) => {
      btn.addEventListener("click", async () => {
        const key = btn.dataset.simToggle;
        simFaultState[key] = simFaultState[key] ? 0 : 1;
        await sendCmd(`SIM ${key} ${simFaultState[key]}`);
        btn.textContent = btn.textContent.replace(/[开关]$/, simFaultState[key] ? "开" : "关");
      });
    });
    $("btnSimRpm").addEventListener("click", () => sendCmd(`SIM RPM ${$("inpSimRpm").value}`));
    $("btnSimRpmOff").addEventListener("click", () => sendCmd("SIM RPM OFF"));
    $("btnSimHxPush").addEventListener("click", () => sendCmd(`SIM HX PUSH ${$("inpSimHxPush").value}`));
    $("btnSimHxPushOff").addEventListener("click", () => sendCmd("SIM HX PUSH OFF"));
    $("btnSimTemp").addEventListener("click", () => sendCmd(`SIM TEMP ${$("inpSimTemp").value}`));
    $("btnSimTempOff").addEventListener("click", () => sendCmd("SIM TEMP OFF"));

    // 原始终端
    const sendRaw = () => {
      const val = $("inpRawCmd").value.trim();
      if (!val) return;
      sendCmd(val);
      $("inpRawCmd").value = "";
    };
    $("btnSendRaw").addEventListener("click", sendRaw);
    $("inpRawCmd").addEventListener("keydown", (e) => {
      if (e.key === "Enter") sendRaw();
    });
    $("btnClearTerm").addEventListener("click", () => ($("terminalLog").innerHTML = ""));

    window.addEventListener("resize", drawChart);
  }

  // ---------------- SSE 实时流订阅 ----------------
  function initSSE() {
    const es = new EventSource("/api/events");
    es.addEventListener("snapshot", (ev) => {
      const snap = JSON.parse(ev.data);
      $("terminalLog").innerHTML = "";
      (snap.logs || []).forEach(appendLog);
      renderState(snap.state || {});
      drawChart();
    });
    es.addEventListener("state", (ev) => {
      renderState(JSON.parse(ev.data));
    });
    es.addEventListener("telemetry", (ev) => {
      const pt = JSON.parse(ev.data);
      renderState(pt);
      pushTelemetryPoint(pt);
    });
    es.addEventListener("log", (ev) => {
      appendLog(JSON.parse(ev.data));
    });
  }

  updateActStrokeUI();
  updateCalWeightNewtonPreview();
  bindEvents();
  refreshPorts();
  refreshLogs();
  initSSE();
  drawChart();
})();
