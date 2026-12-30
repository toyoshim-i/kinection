(() => {
  "use strict";

  const LAYER_COLORS = {
    "F.Cu": "#d12c2c",
    "In1.Cu": "#16a34a",
    "In2.Cu": "#d97706",
    "B.Cu": "#2563eb",
  };

  const state = {
    server: null,
    board: null,
    revision: 0,
    activeJob: null,
    jobHistory: [],
    sseConnected: false,
    themeMode: "auto", // "auto" | "dark" | "light"
    systemDark: window.matchMedia("(prefers-color-scheme: dark)").matches,

    // Viewport transform: screen_x = (u - viewCenterU) * scale + width/2
    //                     screen_y = (viewCenterV - v) * scale + height/2
    viewCenterU: 40,
    viewCenterV: 30,
    scale: 10, // CSS pixels per mm
    hasFittedInitial: false,

    visibleLayers: new Set(["F.Cu", "In1.Cu", "In2.Cu", "B.Cu"]),
    overlays: {
      zones: true,
      tracks: true,
      pads: true,
      vias: true,
      courtyards: true,
      ratsnest: true,
      pourRatsnest: false,
      bottlenecks: true,
      corridors: true,
      labels: true,
      grid: true,
    },

    activeTab: "diagnostics",
    searchQuery: "",

    hoveredItem: null,
    selectedNet: null,
    selectedComponent: null,
    selectedDiagnostic: null,
    flashRect: null,
    flashUntil: 0,
  };

  const dom = {
    a11yStatus: document.getElementById("a11y-status"),
    projectName: document.getElementById("project-name"),
    boardPathLabel: document.getElementById("board-path-label"),
    revisionBadge: document.getElementById("revision-badge"),
    kpiPlaced: document.getElementById("kpi-placed"),
    kpiRouted: document.getElementById("kpi-routed"),
    kpiCopper: document.getElementById("kpi-copper"),
    kpiBottlenecks: document.getElementById("kpi-bottlenecks"),
    kpiDiags: document.getElementById("kpi-diags"),
    liveStatusPill: document.getElementById("live-status-pill"),
    liveStatusText: document.getElementById("live-status-text"),
    themeToggleBtn: document.getElementById("theme-toggle-btn"),
    stopJobBtn: document.getElementById("stop-job-btn"),
    secSetup: document.getElementById("sec-setup"),

    toolbar: document.getElementById("canvas-toolbar"),
    layerToggles: document.getElementById("layer-toggles"),
    canvasWrap: document.getElementById("canvas-wrap"),
    canvas: document.getElementById("pcb-canvas"),
    emptyBanner: document.getElementById("empty-board-banner"),
    emptyTitle: document.getElementById("empty-board-title"),
    emptyDesc: document.getElementById("empty-board-desc"),
    hudCoords: document.getElementById("hud-coords"),
    hudKicad: document.getElementById("hud-kicad"),
    hudZoom: document.getElementById("hud-zoom"),
    hudHover: document.getElementById("hud-hover"),

    consoleDrawer: document.getElementById("console-drawer"),
    consoleCount: document.getElementById("console-count"),
    consoleList: document.getElementById("console-list"),
    toggleConsoleBtn: document.getElementById("toggle-console-btn"),

    tabCountDiags: document.getElementById("tab-count-diags"),
    tabCountNets: document.getElementById("tab-count-nets"),
    tabCountComps: document.getElementById("tab-count-comps"),
    inspectorSearch: document.getElementById("inspector-search"),
    inspectorContent: document.getElementById("inspector-content"),

    explainDialog: document.getElementById("explain-dialog"),
    explainTitle: document.getElementById("explain-title"),
    explainBody: document.getElementById("explain-body"),
  };

  const ctx = dom.canvas.getContext("2d");

  function announce(msg) {
    dom.a11yStatus.textContent = msg;
  }

  function isDarkActive() {
    if (state.themeMode === "dark") return true;
    if (state.themeMode === "light") return false;
    return state.systemDark;
  }

  // Listen for OS color-scheme changes
  window.matchMedia("(prefers-color-scheme: dark)").addEventListener("change", (e) => {
    state.systemDark = e.matches;
    requestRender();
  });

  // Theme toggle
  dom.themeToggleBtn.addEventListener("click", () => {
    const order = ["auto", "dark", "light"];
    const next = order[(order.indexOf(state.themeMode) + 1) % order.length];
    state.themeMode = next;
    if (next === "auto") {
      document.documentElement.removeAttribute("data-theme");
      dom.themeToggleBtn.textContent = "Theme: Auto";
    } else {
      document.documentElement.setAttribute("data-theme", next);
      dom.themeToggleBtn.textContent = `Theme: ${next[0].toUpperCase()}${next.slice(1)}`;
    }
    requestRender();
  });

  // Roving tabindex fallback for toolbar when native focusgroup is unsupported
  function initToolbarFocusFallback(bar) {
    if ("focusGroup" in HTMLElement.prototype) return;
    const items = Array.from(bar.querySelectorAll("button"));
    items.forEach((b, i) => {
      b.tabIndex = i === 0 ? 0 : -1;
    });
    bar.addEventListener("focusin", ({ target }) => {
      if (items.includes(target)) {
        items.forEach((b) => {
          b.tabIndex = b === target ? 0 : -1;
        });
      }
    });
    bar.addEventListener("keydown", (e) => {
      const idx = items.indexOf(document.activeElement);
      if (idx < 0) return;
      let nextIdx = null;
      if (e.key === "ArrowRight") nextIdx = (idx + 1) % items.length;
      else if (e.key === "ArrowLeft") nextIdx = (idx - 1 + items.length) % items.length;
      else if (e.key === "Home") nextIdx = 0;
      else if (e.key === "End") nextIdx = items.length - 1;
      if (nextIdx !== null) {
        e.preventDefault();
        items[nextIdx].focus();
      }
    });
  }
  initToolbarFocusFallback(dom.toolbar);

  // Fallback for <dialog closedby="any"> light-dismiss when native closedBy is unavailable
  if (!("closedBy" in HTMLDialogElement.prototype)) {
    const outside = (e, dialog) => {
      const r = dialog.getBoundingClientRect();
      return e.clientX < r.left || e.clientX > r.right || e.clientY < r.top || e.clientY > r.bottom;
    };
    let pressedOutside = false;
    dom.explainDialog.addEventListener("pointerdown", (e) => {
      pressedOutside = outside(e, dom.explainDialog);
    });
    dom.explainDialog.addEventListener("pointerup", (e) => {
      if (pressedOutside && outside(e, dom.explainDialog)) {
        dom.explainDialog.close();
      }
    });
  }
  dom.explainDialog.addEventListener("close", () => {
    dom.explainDialog.returnValue = "";
  });

  // Coordinate conversions
  function boardToScreen(u, v) {
    const w = dom.canvas.clientWidth;
    const h = dom.canvas.clientHeight;
    return {
      x: (u - state.viewCenterU) * state.scale + w * 0.5,
      y: (state.viewCenterV - v) * state.scale + h * 0.5,
    };
  }

  function screenToBoard(x, y) {
    const w = dom.canvas.clientWidth;
    const h = dom.canvas.clientHeight;
    return {
      u: (x - w * 0.5) / state.scale + state.viewCenterU,
      v: state.viewCenterV - (y - h * 0.5) / state.scale,
    };
  }

  function fitToRect(rect, padFactor = 1.14) {
    const w = Math.max(dom.canvas.clientWidth, 100);
    const h = Math.max(dom.canvas.clientHeight, 100);
    const rw = Math.max(Math.abs(rect.u1 - rect.u0), 2.0) * padFactor;
    const rh = Math.max(Math.abs(rect.v1 - rect.v0), 2.0) * padFactor;
    state.viewCenterU = (rect.u0 + rect.u1) * 0.5;
    state.viewCenterV = (rect.v0 + rect.v1) * 0.5;
    state.scale = Math.max(1.5, Math.min(240, Math.min((w - 36) / rw, (h - 36) / rh)));
    updateHudZoom();
    requestRender();
  }

  function fitBoard() {
    if (state.board && state.board.bbox) {
      fitToRect(state.board.bbox, 1.14);
    } else {
      fitToRect({ u0: 0, v0: 0, u1: 80, v1: 60 }, 1.15);
    }
  }

  function flashTargetRect(rect) {
    state.flashRect = rect;
    state.flashUntil = performance.now() + 1900;
    fitToRect(
      {
        u0: rect.u0 - 3.0,
        v0: rect.v0 - 3.0,
        u1: rect.u1 + 3.0,
        v1: rect.v1 + 3.0,
      },
      1.2
    );
    const tick = () => {
      requestRender();
      if (performance.now() < state.flashUntil) {
        requestAnimationFrame(tick);
      }
    };
    requestAnimationFrame(tick);
  }

  function updateHudZoom() {
    const pct = Math.round((state.scale / 10) * 100);
    dom.hudZoom.textContent = `${pct}% (${state.scale.toFixed(1)} px/mm)`;
  }

  // Toolbar Actions
  document.getElementById("tb-fit").addEventListener("click", () => {
    fitBoard();
    announce("Fitted board to viewport");
  });
  document.getElementById("tb-zoom-in").addEventListener("click", () => {
    state.scale = Math.min(350, state.scale * 1.28);
    updateHudZoom();
    requestRender();
  });
  document.getElementById("tb-zoom-out").addEventListener("click", () => {
    state.scale = Math.max(1.0, state.scale / 1.28);
    updateHudZoom();
    requestRender();
  });
  document.getElementById("tb-clear-sel").addEventListener("click", () => {
    state.selectedNet = null;
    state.selectedComponent = null;
    state.selectedDiagnostic = null;
    renderInspector();
    requestRender();
    announce("Cleared active focus");
  });

  dom.layerToggles.addEventListener("click", (e) => {
    const btn = e.target.closest("button[data-layer]");
    if (!btn) return;
    const layer = btn.dataset.layer;
    const active = btn.getAttribute("aria-pressed") === "true";
    if (active) {
      state.visibleLayers.delete(layer);
      btn.setAttribute("aria-pressed", "false");
    } else {
      state.visibleLayers.add(layer);
      btn.setAttribute("aria-pressed", "true");
    }
    requestRender();
  });

  dom.toolbar.addEventListener("click", (e) => {
    const btn = e.target.closest("button[data-overlay]");
    if (!btn) return;
    const key = btn.dataset.overlay;
    const next = !(btn.getAttribute("aria-pressed") === "true");
    state.overlays[key] = next;
    btn.setAttribute("aria-pressed", String(next));
    requestRender();
  });

  // Console Drawer Collapse
  dom.toggleConsoleBtn.addEventListener("click", () => {
    const collapsed = dom.consoleDrawer.classList.toggle("collapsed");
    dom.toggleConsoleBtn.textContent = collapsed ? "Expand" : "Collapse";
    dom.toggleConsoleBtn.setAttribute("aria-expanded", String(!collapsed));
    resizeCanvas();
  });

  // Canvas ResizeObserver
  let renderPending = false;
  function requestRender() {
    if (renderPending) return;
    renderPending = true;
    requestAnimationFrame(() => {
      renderPending = false;
      drawCanvas();
    });
  }

  function resizeCanvas() {
    const dpr = window.devicePixelRatio || 1;
    const w = dom.canvasWrap.clientWidth;
    const h = dom.canvasWrap.clientHeight;
    if (w <= 0 || h <= 0) return;
    dom.canvas.width = Math.round(w * dpr);
    dom.canvas.height = Math.round(h * dpr);
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    requestRender();
  }

  new ResizeObserver(() => resizeCanvas()).observe(dom.canvasWrap);

  // Canvas Pan, Wheel Zoom, Hover & Click Hit-Testing
  let dragState = null;

  dom.canvas.addEventListener(
    "wheel",
    (e) => {
      e.preventDefault();
      const rect = dom.canvas.getBoundingClientRect();
      const sx = e.clientX - rect.left;
      const sy = e.clientY - rect.top;
      const before = screenToBoard(sx, sy);
      const factor = e.deltaY < 0 ? 1.16 : 1 / 1.16;
      state.scale = Math.max(1.0, Math.min(400, state.scale * factor));
      const after = screenToBoard(sx, sy);
      state.viewCenterU += before.u - after.u;
      state.viewCenterV += before.v - after.v;
      updateHudZoom();
      requestRender();
    },
    { passive: false }
  );

  dom.canvas.addEventListener("pointerdown", (e) => {
    if (e.button !== 0 && e.button !== 1) return;
    dom.canvas.setPointerCapture(e.pointerId);
    dragState = {
      pointerId: e.pointerId,
      startX: e.clientX,
      startY: e.clientY,
      startU: state.viewCenterU,
      startV: state.viewCenterV,
      moved: false,
    };
  });

  dom.canvas.addEventListener("pointermove", (e) => {
    const rect = dom.canvas.getBoundingClientRect();
    const sx = e.clientX - rect.left;
    const sy = e.clientY - rect.top;
    const pt = screenToBoard(sx, sy);

    dom.hudCoords.textContent = `u = ${pt.u.toFixed(2)} mm, v = ${pt.v.toFixed(2)} mm`;
    const ox = state.board ? state.board.frame.origin_x : 100.0;
    const oy = state.board ? state.board.frame.origin_y : 170.0;
    dom.hudKicad.textContent = `KiCad (${(ox + pt.u).toFixed(2)}, ${(oy - pt.v).toFixed(2)})`;

    if (dragState && dragState.pointerId === e.pointerId) {
      const dx = e.clientX - dragState.startX;
      const dy = e.clientY - dragState.startY;
      if (Math.hypot(dx, dy) > 3) {
        dragState.moved = true;
        dom.canvas.classList.add("panning");
      }
      if (dragState.moved) {
        state.viewCenterU = dragState.startU - dx / state.scale;
        state.viewCenterV = dragState.startV + dy / state.scale;
        requestRender();
        return;
      }
    }

    const hit = hitTestBoard(pt.u, pt.v);
    if (hitKey(hit) !== hitKey(state.hoveredItem)) {
      state.hoveredItem = hit;
      updateHoverHud(hit);
      requestRender();
    }
  });

  dom.canvas.addEventListener("pointerup", (e) => {
    if (!dragState || dragState.pointerId !== e.pointerId) return;
    const wasMoved = dragState.moved;
    dragState = null;
    dom.canvas.classList.remove("panning");
    if (!wasMoved) {
      const rect = dom.canvas.getBoundingClientRect();
      const pt = screenToBoard(e.clientX - rect.left, e.clientY - rect.top);
      const hit = hitTestBoard(pt.u, pt.v);
      applyCanvasSelection(hit);
    }
  });

  dom.canvas.addEventListener("keydown", (e) => {
    const panStep = 36 / state.scale;
    if (e.key === "f" || e.key === "F" || e.key === "0") {
      fitBoard();
    } else if (e.key === "+" || e.key === "=") {
      state.scale = Math.min(350, state.scale * 1.25);
      updateHudZoom();
      requestRender();
    } else if (e.key === "-") {
      state.scale = Math.max(1.0, state.scale / 1.25);
      updateHudZoom();
      requestRender();
    } else if (e.key === "ArrowLeft") {
      state.viewCenterU -= panStep;
      requestRender();
    } else if (e.key === "ArrowRight") {
      state.viewCenterU += panStep;
      requestRender();
    } else if (e.key === "ArrowUp") {
      state.viewCenterV += panStep;
      requestRender();
    } else if (e.key === "ArrowDown") {
      state.viewCenterV -= panStep;
      requestRender();
    } else if (e.key === "Escape") {
      state.selectedNet = null;
      state.selectedComponent = null;
      state.selectedDiagnostic = null;
      renderInspector();
      requestRender();
    }
  });

  function hitKey(item) {
    if (!item) return "";
    return `${item.kind}:${item.id}`;
  }

  function pointToSegmentDist(px, py, ax, ay, bx, by) {
    const dx = bx - ax;
    const dy = by - ay;
    const len2 = dx * dx + dy * dy;
    if (len2 < 1e-9) return Math.hypot(px - ax, py - ay);
    const t = Math.max(0, Math.min(1, ((px - ax) * dx + (py - ay) * dy) / len2));
    return Math.hypot(px - (ax + t * dx), py - (ay + t * dy));
  }

  function pointInPoly(u, v, poly) {
    if (!poly || poly.length < 3) return false;
    let inside = false;
    for (let i = 0, j = poly.length - 1; i < poly.length; j = i++) {
      const ui = poly[i].u, vi = poly[i].v;
      const uj = poly[j].u, vj = poly[j].v;
      const intersect = (vi > v) !== (vj > v) && u < ((uj - ui) * (v - vi)) / (vj - vi + 1e-12) + ui;
      if (intersect) inside = !inside;
    }
    return inside;
  }

  function hitTestBoard(u, v) {
    const b = state.board;
    if (!b) return null;
    const tolMm = Math.max(0.18, 6 / state.scale);

    // 1. Vias
    if (state.overlays.vias) {
      for (const via of b.vias) {
        if (Math.hypot(u - via.at.u, v - via.at.v) <= via.diameter_mm * 0.5 + tolMm * 0.5) {
          return { kind: "via", id: via.id, data: via, net: via.net };
        }
      }
    }

    // 2. Pads
    if (state.overlays.pads) {
      for (const pad of b.pads) {
        const layerOk =
          pad.copper_layers.length === 0 ||
          pad.copper_layers.some((l) => state.visibleLayers.has(l));
        if (!layerOk) continue;
        const rad = (-pad.angle_deg * Math.PI) / 180;
        const du = u - pad.center.u;
        const dv = v - pad.center.v;
        const lu = du * Math.cos(rad) - dv * Math.sin(rad);
        const lv = du * Math.sin(rad) + dv * Math.cos(rad);
        if (
          Math.abs(lu) <= pad.size_w * 0.5 + tolMm * 0.25 &&
          Math.abs(lv) <= pad.size_h * 0.5 + tolMm * 0.25
        ) {
          return {
            kind: "pad",
            id: `${pad.component_path}.${pad.pad_number}`,
            data: pad,
            net: pad.net || null,
            component: pad.component_path,
          };
        }
      }
    }

    // 3. Tracks
    if (state.overlays.tracks) {
      for (const trk of b.tracks) {
        if (!state.visibleLayers.has(trk.layer)) continue;
        const d = pointToSegmentDist(u, v, trk.start.u, trk.start.v, trk.end.u, trk.end.v);
        if (d <= trk.width_mm * 0.5 + tolMm * 0.45) {
          return { kind: "track", id: trk.id, data: trk, net: trk.net };
        }
      }
    }

    // 4. Components (courtyard)
    for (const comp of b.components) {
      if (comp.courtyard && pointInPoly(u, v, comp.courtyard)) {
        return { kind: "component", id: comp.path, data: comp, component: comp.path };
      }
    }

    return null;
  }

  function updateHoverHud(hit) {
    if (!hit) {
      dom.hudHover.textContent = "Hover board items to inspect; click to lock focus";
      return;
    }
    if (hit.kind === "pad") {
      const p = hit.data;
      dom.hudHover.textContent = `Pad ${p.component_ref}.${p.pad_number} (${p.component_path}) → ${p.net || "unconnected"} [${p.copper_layers.join(",")}]`;
    } else if (hit.kind === "track") {
      const t = hit.data;
      dom.hudHover.textContent = `Track ${t.net} on ${t.layer} (w=${t.width_mm} mm, ${t.provenance}${t.locked ? ", locked" : ""})`;
    } else if (hit.kind === "via") {
      const v = hit.data;
      dom.hudHover.textContent = `Via ${v.net} (${v.diameter_mm}/${v.drill_mm} mm, ${v.provenance})`;
    } else if (hit.kind === "component") {
      const c = hit.data;
      dom.hudHover.textContent = `${c.refdes} (${c.path}) · ${c.value} · ${c.footprint_id} [${c.constraint}]`;
    }
  }

  function applyCanvasSelection(hit) {
    if (!hit) {
      state.selectedNet = null;
      state.selectedComponent = null;
      renderInspector();
      requestRender();
      return;
    }
    state.selectedNet = hit.net || null;
    state.selectedComponent = hit.component || null;
    state.selectedItem = hit;
    setActiveTab("selection");
    requestRender();
  }

  // Main 2D Canvas PCB Renderer
  function drawCanvas() {
    const w = dom.canvas.clientWidth;
    const h = dom.canvas.clientHeight;
    if (w <= 0 || h <= 0) return;

    const dark = isDarkActive();
    ctx.clearRect(0, 0, w, h);
    ctx.fillStyle = dark ? "#090f18" : "#fafbfc";
    ctx.fillRect(0, 0, w, h);

    if (state.overlays.grid) {
      drawGridAndRulers(w, h, dark);
    }

    const b = state.board;
    if (!b) return;

    const focusNet = state.selectedNet || (state.hoveredItem && state.hoveredItem.net) || null;
    const focusComp =
      state.selectedComponent || (state.hoveredItem && state.hoveredItem.component) || null;

    // 1. Copper Pour Zones
    if (state.overlays.zones) {
      for (const z of b.zones) {
        if (!state.visibleLayers.has(z.layer)) continue;
        if (!z.polygon || z.polygon.length < 3) continue;
        const base = LAYER_COLORS[z.layer] || "#7c3aed";
        const isFocus = focusNet && z.net === focusNet;
        ctx.save();
        tracePolygon(z.polygon);
        ctx.globalAlpha = isFocus ? 0.22 : focusNet ? 0.05 : 0.11;
        ctx.fillStyle = base;
        ctx.fill();
        ctx.globalAlpha = isFocus ? 0.75 : 0.35;
        ctx.strokeStyle = base;
        ctx.setLineDash([5, 4]);
        ctx.lineWidth = 1.2;
        ctx.stroke();
        ctx.restore();
      }
    }

    // 2. Keepouts & Corridors
    if (state.overlays.corridors) {
      for (const ko of b.keepouts) {
        if (!ko.polygon || ko.polygon.length < 3) continue;
        ctx.save();
        tracePolygon(ko.polygon);
        ctx.fillStyle = "rgba(239, 68, 68, 0.13)";
        ctx.fill();
        ctx.strokeStyle = "rgba(220, 38, 38, 0.8)";
        ctx.setLineDash([4, 3]);
        ctx.lineWidth = 1.3;
        ctx.stroke();
        ctx.restore();
      }
      for (const corr of b.corridors) {
        for (const reg of corr.regions || []) {
          drawWorldRect(
            reg.rect,
            reg.cost < 0 ? "rgba(244, 63, 94, 0.55)" : "rgba(56, 189, 248, 0.55)",
            reg.cost < 0 ? "rgba(244, 63, 94, 0.07)" : "rgba(56, 189, 248, 0.07)",
            [6, 4],
            `${corr.name}:${reg.layer}`
          );
        }
        for (const vr of corr.via_regions || []) {
          drawWorldRect(vr, "rgba(16, 185, 129, 0.65)", "rgba(16, 185, 129, 0.06)", [3, 3], `${corr.name}:via`);
        }
      }
    }

    // 3. Board Outline & Cutouts (Edge.Cuts)
    if (b.outer_contour && b.outer_contour.length >= 3) {
      ctx.save();
      tracePolygon(b.outer_contour);
      ctx.strokeStyle = dark ? "#e2e8f0" : "#111827";
      ctx.lineWidth = 2.0;
      ctx.stroke();
      ctx.restore();
    }
    for (const cut of b.cutouts || []) {
      ctx.save();
      tracePolygon(cut);
      ctx.fillStyle = dark ? "rgba(15, 23, 42, 0.65)" : "rgba(226, 232, 240, 0.55)";
      ctx.fill();
      ctx.strokeStyle = dark ? "#cbd5e1" : "#1e293b";
      ctx.lineWidth = 1.5;
      ctx.stroke();
      ctx.restore();
    }

    // 4. Component Courtyards
    if (state.overlays.courtyards) {
      for (const comp of b.components) {
        if (!comp.courtyard || comp.courtyard.length < 3) continue;
        const isBack = comp.placement && comp.placement.side === "back";
        const isSel = focusComp === comp.path;
        ctx.save();
        tracePolygon(comp.courtyard);
        if (isSel) {
          ctx.fillStyle = dark ? "rgba(56, 189, 248, 0.14)" : "rgba(3, 105, 161, 0.10)";
          ctx.fill();
          ctx.strokeStyle = dark ? "#38bdf8" : "#0284c7";
          ctx.lineWidth = 2.0;
        } else {
          ctx.strokeStyle = isBack
            ? dark ? "rgba(96, 165, 250, 0.65)" : "rgba(37, 99, 235, 0.62)"
            : dark ? "rgba(148, 163, 184, 0.55)" : "rgba(100, 116, 139, 0.68)";
          ctx.lineWidth = 1.1;
          if (comp.locked) ctx.setLineDash([4, 2]);
        }
        ctx.stroke();
        ctx.restore();
      }
    }

    // 5. Copper Tracks (draw Back -> Inner -> Front so F.Cu sits cleanly on top)
    if (state.overlays.tracks) {
      const layerOrder = ["B.Cu", "In2.Cu", "In1.Cu", "F.Cu"];
      const drawTrack = (trk) => {
        if (!state.visibleLayers.has(trk.layer)) return;
        const p0 = boardToScreen(trk.start.u, trk.start.v);
        const p1 = boardToScreen(trk.end.u, trk.end.v);
        const isFocus = focusNet && trk.net === focusNet;
        const pxWidth = Math.max(1.25, trk.width_mm * state.scale);
        ctx.save();
        ctx.lineCap = "round";
        ctx.globalAlpha = focusNet ? (isFocus ? 0.98 : 0.16) : 0.86;
        if (isFocus) {
          ctx.strokeStyle = dark ? "#fde047" : "#facc15";
          ctx.lineWidth = pxWidth + 3.0;
          ctx.beginPath();
          ctx.moveTo(p0.x, p0.y);
          ctx.lineTo(p1.x, p1.y);
          ctx.stroke();
        }
        ctx.strokeStyle = LAYER_COLORS[trk.layer] || "#8b5cf6";
        ctx.lineWidth = pxWidth;
        ctx.beginPath();
        ctx.moveTo(p0.x, p0.y);
        ctx.lineTo(p1.x, p1.y);
        ctx.stroke();
        ctx.restore();
      };
      for (const lyr of layerOrder) {
        for (const trk of b.tracks) {
          if (trk.layer === lyr) drawTrack(trk);
        }
      }
    }

    // 6. Pads
    if (state.overlays.pads) {
      for (const pad of b.pads) {
        const hasF = pad.copper_layers.includes("F.Cu");
        const hasB = pad.copper_layers.includes("B.Cu");
        const visible =
          pad.copper_layers.length === 0 ||
          pad.copper_layers.some((l) => state.visibleLayers.has(l));
        if (!visible) continue;

        const sc = boardToScreen(pad.center.u, pad.center.v);
        const pw = Math.max(1.8, pad.size_w * state.scale);
        const ph = Math.max(1.8, pad.size_h * state.scale);
        const isFocus =
          (focusNet && pad.net === focusNet) || (focusComp && pad.component_path === focusComp);

        let fillColor = "#94a3b8";
        if (pad.kind === "np_thru_hole" || pad.copper_layers.length === 0) {
          fillColor = dark ? "#475569" : "#cbd5e1";
        } else if (hasF && hasB) {
          fillColor = "#d97706";
        } else if (hasF) {
          fillColor = LAYER_COLORS["F.Cu"];
        } else if (hasB) {
          fillColor = LAYER_COLORS["B.Cu"];
        }

        ctx.save();
        ctx.translate(sc.x, sc.y);
        // Board Frame +angle_deg is CCW; screen +Y is down, so rotate by -angle_deg
        ctx.rotate((-pad.angle_deg * Math.PI) / 180);
        ctx.globalAlpha = focusNet && pad.net !== focusNet ? 0.25 : 0.92;
        ctx.fillStyle = fillColor;

        drawPadShape(pad.shape, pw, ph);
        ctx.fill();

        if (isFocus) {
          ctx.strokeStyle = dark ? "#fde047" : "#ca8a04";
          ctx.lineWidth = 1.8;
          ctx.stroke();
        }

        // Pin 1 marker
        if (pad.pad_number === "1" && pw >= 4 && ph >= 4) {
          const r = Math.max(1.5, Math.min(pw, ph) * 0.2);
          ctx.fillStyle = "#facc15";
          ctx.beginPath();
          ctx.arc(0, 0, r, 0, Math.PI * 2);
          ctx.fill();
        }

        // Drill hole
        if (pad.drill_mm && pad.drill_mm > 0) {
          const dr = Math.max(1.0, pad.drill_mm * state.scale * 0.5);
          ctx.fillStyle = dark ? "#090f18" : "#fafbfc";
          ctx.beginPath();
          ctx.arc(0, 0, dr, 0, Math.PI * 2);
          ctx.fill();
        }
        ctx.restore();

        // High-zoom pad number & net label
        if (state.overlays.labels && Math.min(pw, ph) >= 18) {
          ctx.save();
          ctx.fillStyle = "#ffffff";
          ctx.font = "600 9.5px ui-monospace, monospace";
          ctx.textAlign = "center";
          ctx.textBaseline = "middle";
          ctx.fillText(pad.pad_number, sc.x, sc.y);
          ctx.restore();
        }
      }
    }

    // 7. Vias
    if (state.overlays.vias) {
      for (const via of b.vias) {
        const sc = boardToScreen(via.at.u, via.at.v);
        const outerR = Math.max(2.0, via.diameter_mm * state.scale * 0.5);
        const innerR = Math.max(0.9, via.drill_mm * state.scale * 0.5);
        const isFocus = focusNet && via.net === focusNet;
        const isStitch = via.provenance === "stitch";

        ctx.save();
        ctx.globalAlpha = focusNet ? (isFocus ? 1.0 : 0.2) : 0.95;
        ctx.fillStyle = isFocus
          ? "#eab308"
          : isStitch
            ? "#0d9488"
            : dark ? "#cbd5e1" : "#334155";
        ctx.beginPath();
        ctx.arc(sc.x, sc.y, outerR, 0, Math.PI * 2);
        ctx.fill();

        ctx.fillStyle = dark ? "#090f18" : "#fafbfc";
        ctx.beginPath();
        ctx.arc(sc.x, sc.y, innerR, 0, Math.PI * 2);
        ctx.fill();
        ctx.restore();
      }
    }

    // 8. Unrouted Ratsnest MST
    if (state.overlays.ratsnest) {
      for (const edge of b.ratsnest) {
        if (!state.overlays.pourRatsnest && edge.role === "pour") continue;
        const isFocus = focusNet && edge.net === focusNet;
        if (focusNet && !isFocus) continue;
        const p0 = boardToScreen(edge.a.u, edge.a.v);
        const p1 = boardToScreen(edge.b.u, edge.b.v);
        ctx.save();
        ctx.strokeStyle = isFocus ? "#facc15" : "#f97316";
        ctx.lineWidth = isFocus ? 1.8 : 1.15;
        ctx.setLineDash([4, 3]);
        ctx.globalAlpha = isFocus ? 0.98 : 0.78;
        ctx.beginPath();
        ctx.moveTo(p0.x, p0.y);
        ctx.lineTo(p1.x, p1.y);
        ctx.stroke();
        ctx.restore();
      }
    }

    // 9. Channel Bottlenecks & Diagnostic Regions
    if (state.overlays.bottlenecks) {
      if (b.estimate && b.estimate.bottleneck_cuts) {
        for (const cut of b.estimate.bottleneck_cuts) {
          if (cut.requested_tracks <= cut.total_estimated_capacity) continue;
          const p0 = boardToScreen(cut.cut_start.u, cut.cut_start.v);
          const p1 = boardToScreen(cut.cut_end.u, cut.cut_end.v);
          ctx.save();
          ctx.strokeStyle = "#ec4899";
          ctx.lineWidth = 2.2;
          ctx.beginPath();
          ctx.moveTo(p0.x, p0.y);
          ctx.lineTo(p1.x, p1.y);
          ctx.stroke();
          ctx.restore();
        }
      }

      for (const diag of b.diagnostics) {
        const col =
          diag.severity === "error"
            ? "#f43f5e"
            : diag.severity === "warning"
              ? "#f59e0b"
              : "#38bdf8";
        if (diag.region) {
          drawWorldRect(diag.region, col, `${col}18`, [5, 3], diag.code);
        } else if (diag.location) {
          const sc = boardToScreen(diag.location.u, diag.location.v);
          ctx.save();
          ctx.strokeStyle = col;
          ctx.lineWidth = 1.8;
          ctx.beginPath();
          ctx.arc(sc.x, sc.y, 9, 0, Math.PI * 2);
          ctx.moveTo(sc.x - 13, sc.y);
          ctx.lineTo(sc.x + 13, sc.y);
          ctx.moveTo(sc.x, sc.y - 13);
          ctx.lineTo(sc.x, sc.y + 13);
          ctx.stroke();
          ctx.restore();
        }
      }
    }

    // 10. Component RefDes Labels
    if (state.overlays.labels) {
      ctx.save();
      ctx.font = "600 10.5px ui-monospace, monospace";
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      for (const comp of b.components) {
        if (!comp.placement || comp.silk_hidden) continue;
        const pos = comp.silk_pos || comp.placement;
        const sc = boardToScreen(pos.u, pos.v);
        if (sc.x < -40 || sc.x > w + 40 || sc.y < -20 || sc.y > h + 20) continue;
        const label = comp.refdes || comp.path;
        const tw = ctx.measureText(label).width;
        ctx.fillStyle = dark ? "rgba(15, 23, 42, 0.78)" : "rgba(255, 255, 255, 0.82)";
        ctx.fillRect(sc.x - tw * 0.5 - 3, sc.y - 7, tw + 6, 14);
        ctx.fillStyle = dark ? "#e2e8f0" : "#0f172a";
        ctx.fillText(label, sc.x, sc.y);
      }
      ctx.restore();
    }

    // 11. Flash Zoom Highlight Box
    if (state.flashRect && performance.now() < state.flashUntil) {
      const remain = (state.flashUntil - performance.now()) / 1900;
      const p0 = boardToScreen(state.flashRect.u0, state.flashRect.v1);
      const p1 = boardToScreen(state.flashRect.u1, state.flashRect.v0);
      ctx.save();
      ctx.strokeStyle = "#38bdf8";
      ctx.globalAlpha = Math.min(1, remain * 1.4);
      ctx.lineWidth = 2.6;
      ctx.strokeRect(p0.x, p0.y, p1.x - p0.x, p1.y - p0.y);
      ctx.restore();
    }
  }

  function tracePolygon(pts) {
    ctx.beginPath();
    pts.forEach((pt, idx) => {
      const sc = boardToScreen(pt.u, pt.v);
      if (idx === 0) ctx.moveTo(sc.x, sc.y);
      else ctx.lineTo(sc.x, sc.y);
    });
    ctx.closePath();
  }

  function drawWorldRect(rect, stroke, fill, dash, label) {
    const p0 = boardToScreen(rect.u0, rect.v1);
    const p1 = boardToScreen(rect.u1, rect.v0);
    const rw = p1.x - p0.x;
    const rh = p1.y - p0.y;
    ctx.save();
    ctx.fillStyle = fill;
    ctx.fillRect(p0.x, p0.y, rw, rh);
    ctx.strokeStyle = stroke;
    ctx.lineWidth = 1.4;
    if (dash) ctx.setLineDash(dash);
    ctx.strokeRect(p0.x, p0.y, rw, rh);
    if (label && Math.abs(rw) > 28) {
      ctx.setLineDash([]);
      ctx.fillStyle = stroke;
      ctx.font = "600 10px ui-monospace, monospace";
      ctx.fillText(label, p0.x + 4, p0.y + 11);
    }
    ctx.restore();
  }

  function drawPadShape(shape, w, h) {
    ctx.beginPath();
    if (shape === "circle") {
      ctx.arc(0, 0, Math.min(w, h) * 0.5, 0, Math.PI * 2);
    } else if (shape === "oval") {
      const r = Math.min(w, h) * 0.5;
      ctx.roundRect(-w * 0.5, -h * 0.5, w, h, r);
    } else if (shape === "round_rect") {
      const r = Math.min(w, h) * 0.22;
      ctx.roundRect(-w * 0.5, -h * 0.5, w, h, r);
    } else {
      ctx.rect(-w * 0.5, -h * 0.5, w, h);
    }
  }

  function drawGridAndRulers(w, h, dark) {
    const targetPx = 65;
    const rawStep = targetPx / state.scale;
    const steps = [0.1, 0.2, 0.5, 1, 2, 5, 10, 20, 50, 100];
    const majorStep = steps.find((s) => s >= rawStep) || 100;
    const minorStep = majorStep / 5;

    const tl = screenToBoard(0, 0);
    const br = screenToBoard(w, h);
    const uMin = Math.floor(tl.u / minorStep) * minorStep;
    const uMax = Math.ceil(br.u / minorStep) * minorStep;
    const vMin = Math.floor(br.v / minorStep) * minorStep;
    const vMax = Math.ceil(tl.v / minorStep) * minorStep;

    ctx.save();
    if (minorStep * state.scale >= 9) {
      ctx.strokeStyle = dark ? "#121b29" : "#eef1f5";
      ctx.lineWidth = 1;
      ctx.beginPath();
      for (let u = uMin; u <= uMax; u += minorStep) {
        const x = Math.round(boardToScreen(u, 0).x) + 0.5;
        ctx.moveTo(x, 0);
        ctx.lineTo(x, h);
      }
      for (let v = vMin; v <= vMax; v += minorStep) {
        const y = Math.round(boardToScreen(0, v).y) + 0.5;
        ctx.moveTo(0, y);
        ctx.lineTo(w, y);
      }
      ctx.stroke();
    }

    const uMajMin = Math.floor(tl.u / majorStep) * majorStep;
    const vMajMin = Math.floor(br.v / majorStep) * majorStep;
    ctx.strokeStyle = dark ? "#1a273b" : "#dce2ea";
    ctx.lineWidth = 1;
    ctx.beginPath();
    for (let u = uMajMin; u <= uMax; u += majorStep) {
      const x = Math.round(boardToScreen(u, 0).x) + 0.5;
      ctx.moveTo(x, 0);
      ctx.lineTo(x, h);
    }
    for (let v = vMajMin; v <= vMax; v += majorStep) {
      const y = Math.round(boardToScreen(0, v).y) + 0.5;
      ctx.moveTo(0, y);
      ctx.lineTo(w, y);
    }
    ctx.stroke();

    // Origin axes (u=0, v=0)
    const orig = boardToScreen(0, 0);
    ctx.strokeStyle = dark ? "#334155" : "#94a3b8";
    ctx.lineWidth = 1.3;
    ctx.beginPath();
    ctx.moveTo(orig.x, 0);
    ctx.lineTo(orig.x, h);
    ctx.moveTo(0, orig.y);
    ctx.lineTo(w, orig.y);
    ctx.stroke();

    // Coordinate ruler labels
    ctx.fillStyle = dark ? "#64748b" : "#475569";
    ctx.font = "10px ui-monospace, monospace";
    const decimals = majorStep < 1 ? 1 : 0;
    for (let u = uMajMin; u <= uMax; u += majorStep) {
      const x = boardToScreen(u, 0).x;
      if (x > 26 && x < w - 20) {
        ctx.fillText(`${u.toFixed(decimals)}`, x + 3, 12);
      }
    }
    for (let v = vMajMin; v <= vMax; v += majorStep) {
      const y = boardToScreen(0, v).y;
      if (y > 22 && y < h - 34) {
        ctx.fillText(`${v.toFixed(decimals)}`, 4, y - 3);
      }
    }
    ctx.restore();
  }

  // Inspector Tabs & Rendering
  document.querySelector(".inspector-tabs").addEventListener("click", (e) => {
    const btn = e.target.closest("button[data-tab]");
    if (!btn) return;
    setActiveTab(btn.dataset.tab);
  });

  function setActiveTab(tab) {
    state.activeTab = tab;
    document.querySelectorAll(".insp-tab").forEach((b) => {
      b.setAttribute("aria-selected", String(b.dataset.tab === tab));
    });
    renderInspector();
  }

  dom.inspectorSearch.addEventListener("input", () => {
    state.searchQuery = dom.inspectorSearch.value.trim().toLowerCase();
    renderInspector();
  });

  function escapeHtml(s) {
    return String(s ?? "")
      .replaceAll("&", "&amp;")
      .replaceAll("<", "&lt;")
      .replaceAll(">", "&gt;")
      .replaceAll('"', "&quot;");
  }

  function renderInspector() {
    const b = state.board;
    if (!b) {
      dom.inspectorContent.innerHTML = `<div class="console-empty">No board state loaded yet.</div>`;
      return;
    }

    const q = state.searchQuery;
    if (state.activeTab === "diagnostics") {
      renderDiagnosticsTab(b, q);
    } else if (state.activeTab === "nets") {
      renderNetsTab(b, q);
    } else if (state.activeTab === "components") {
      renderComponentsTab(b, q);
    } else {
      renderSelectionTab(b);
    }
  }

  function renderDiagnosticsTab(b, q) {
    const diags = b.diagnostics.filter(
      (d) =>
        !q ||
        d.code.toLowerCase().includes(q) ||
        d.message.toLowerCase().includes(q) ||
        (d.nets || []).some((n) => n.toLowerCase().includes(q))
    );

    if (diags.length === 0) {
      dom.inspectorContent.innerHTML = `<div class="insp-card"><strong>No active diagnostics</strong><span class="muted-note">Placement validation and channel capacity checks report 0 issues.</span></div>`;
      return;
    }

    dom.inspectorContent.innerHTML = diags
      .map(
        (d, idx) => `
      <div class="insp-card interactive" data-diag-idx="${idx}" data-severity="${escapeHtml(d.severity)}">
        <div class="insp-row">
          <span class="code-chip">${escapeHtml(d.code)}</span>
          <button type="button" class="btn btn-subtle btn-xs" data-explain-code="${escapeHtml(d.code)}">Explain</button>
        </div>
        <div>${escapeHtml(d.message)}</div>
        <div class="muted-note mono">${formatDiagWhere(d)}</div>
      </div>`
      )
      .join("");

    dom.inspectorContent.querySelectorAll("[data-diag-idx]").forEach((card) => {
      const diag = diags[Number(card.dataset.diagIdx)];
      card.addEventListener("click", (e) => {
        if (e.target.closest("[data-explain-code]")) return;
        zoomToDiagnostic(diag);
      });
    });

    dom.inspectorContent.querySelectorAll("[data-explain-code]").forEach((btn) => {
      btn.addEventListener("click", () => openExplainModal(btn.dataset.explainCode));
    });
  }

  function formatDiagWhere(d) {
    const parts = [];
    if (d.location) parts.push(`at (${d.location.u.toFixed(2)}, ${d.location.v.toFixed(2)})`);
    if (d.region) {
      parts.push(
        `in [${d.region.u0.toFixed(1)}, ${d.region.v0.toFixed(1)} .. ${d.region.u1.toFixed(1)}, ${d.region.v1.toFixed(1)}]`
      );
    }
    if (d.layer) parts.push(`on ${d.layer}`);
    return parts.join(" ") || "board-wide";
  }

  function zoomToDiagnostic(d) {
    if (d.nets && d.nets.length > 0) {
      state.selectedNet = d.nets[0];
    }
    if (d.instances && d.instances.length > 0) {
      state.selectedComponent = d.instances[0];
    }
    if (d.region) {
      flashTargetRect(d.region);
    } else if (d.location) {
      flashTargetRect({
        u0: d.location.u - 2.0,
        v0: d.location.v - 2.0,
        u1: d.location.u + 2.0,
        v1: d.location.v + 2.0,
      });
    } else {
      requestRender();
    }
  }

  async function openExplainModal(code) {
    dom.explainTitle.textContent = `kinection explain ${code}`;
    dom.explainBody.textContent = "Loading rule documentation…";
    dom.explainDialog.showModal();
    try {
      const res = await fetch(`/api/explain?code=${encodeURIComponent(code)}`);
      const json = await res.json();
      dom.explainBody.textContent = json.ok ? json.explanation : json.error || "Rule not found";
    } catch (err) {
      dom.explainBody.textContent = `Failed to load explanation: ${err}`;
    }
  }

  function renderNetsTab(b, q) {
    const nets = b.nets.filter(
      (n) =>
        !q ||
        n.name.toLowerCase().includes(q) ||
        n.role.toLowerCase().includes(q) ||
        (n.netclass && n.netclass.toLowerCase().includes(q))
    );

    dom.inspectorContent.innerHTML = nets
      .map((n) => {
        const sel = state.selectedNet === n.name ? "selected" : "";
        const badge =
          n.role === "pour"
            ? "pour"
            : n.fully_routed
              ? "✓ routed"
              : `⚠ ${n.clusters} clusters`;
        return `
        <div class="insp-card interactive ${sel}" data-net-name="${escapeHtml(n.name)}">
          <div class="insp-row">
            <strong class="mono">${escapeHtml(n.name)}</strong>
            <span class="role-tag">${escapeHtml(badge)}</span>
          </div>
          <div class="muted-note mono">
            ${escapeHtml(n.role)} · w=${n.width_mm} mm · ${n.track_length_mm.toFixed(2)} mm · ${n.via_count} vias (${n.placed_pads}/${n.total_pads} pads)
          </div>
        </div>`;
      })
      .join("");

    dom.inspectorContent.querySelectorAll("[data-net-name]").forEach((card) => {
      card.addEventListener("click", () => {
        const name = card.dataset.netName;
        state.selectedNet = state.selectedNet === name ? null : name;
        renderInspector();
        requestRender();
      });
    });
  }

  function renderComponentsTab(b, q) {
    const comps = b.components.filter(
      (c) =>
        !q ||
        c.path.toLowerCase().includes(q) ||
        c.refdes.toLowerCase().includes(q) ||
        c.value.toLowerCase().includes(q) ||
        c.footprint_id.toLowerCase().includes(q)
    );

    dom.inspectorContent.innerHTML = comps
      .map((c) => {
        const sel = state.selectedComponent === c.path ? "selected" : "";
        const pos = c.placement
          ? `(${c.placement.u.toFixed(2)}, ${c.placement.v.toFixed(2)}) ${c.placement.rot_deg}° ${c.placement.side}`
          : "unplaced";
        return `
        <div class="insp-card interactive ${sel}" data-comp-path="${escapeHtml(c.path)}">
          <div class="insp-row">
            <strong>${escapeHtml(c.refdes)} <span class="muted-note mono">${escapeHtml(c.path)}</span></strong>
            <span class="role-tag">${c.locked ? "locked" : escapeHtml(c.constraint)}</span>
          </div>
          <div class="muted-note">${escapeHtml(c.value)} · <span class="mono">${escapeHtml(c.footprint_id)}</span></div>
          <div class="muted-note mono">${escapeHtml(pos)}</div>
        </div>`;
      })
      .join("");

    dom.inspectorContent.querySelectorAll("[data-comp-path]").forEach((card) => {
      card.addEventListener("click", () => {
        const path = card.dataset.compPath;
        state.selectedComponent = path;
        const comp = b.components.find((x) => x.path === path);
        if (comp && comp.placement) {
          flashTargetRect({
            u0: comp.placement.u - 5,
            v0: comp.placement.v - 5,
            u1: comp.placement.u + 5,
            v1: comp.placement.v + 5,
          });
        }
        renderInspector();
      });
    });
  }

  function renderSelectionTab(b) {
    const cards = [];
    if (state.selectedComponent) {
      const c = b.components.find((x) => x.path === state.selectedComponent);
      if (c) {
        const pl = c.placement
          ? `(${c.placement.u.toFixed(3)}, ${c.placement.v.toFixed(3)}) mm, ${c.placement.rot_deg}°, ${c.placement.side}`
          : "unplaced";
        cards.push(`
          <div class="insp-card">
            <div class="insp-row">
              <strong>Component ${escapeHtml(c.refdes)}</strong>
              <button type="button" class="btn btn-subtle btn-xs" id="focus-zoom-comp">Zoom</button>
            </div>
            <dl class="kv-table">
              <dt>Kinema Path</dt><dd>${escapeHtml(c.path)}</dd>
              <dt>Value</dt><dd>${escapeHtml(c.value)}</dd>
              <dt>Footprint</dt><dd>${escapeHtml(c.footprint_id)}</dd>
              <dt>MPN</dt><dd>${escapeHtml(c.mpn || "—")}</dd>
              <dt>Placement</dt><dd>${escapeHtml(pl)}</dd>
              <dt>Constraint</dt><dd>${escapeHtml(c.constraint)}</dd>
              <dt>Block</dt><dd>${escapeHtml(c.block_id || "—")}</dd>
              <dt>Pads</dt><dd>${c.pad_count}</dd>
            </dl>
          </div>`);
      }
    }

    if (state.selectedNet) {
      const n = b.nets.find((x) => x.name === state.selectedNet);
      if (n) {
        cards.push(`
          <div class="insp-card">
            <div class="insp-row">
              <strong>Net ${escapeHtml(n.name)}</strong>
              <button type="button" class="btn btn-subtle btn-xs" id="use-net-in-router">Use in Router</button>
            </div>
            <dl class="kv-table">
              <dt>Role</dt><dd>${escapeHtml(n.role)}</dd>
              <dt>Status</dt><dd>${n.fully_routed ? "Fully Routed" : `Unrouted (${n.clusters} clusters)`}</dd>
              <dt>Width / Clr</dt><dd>${n.width_mm} / ${n.clearance_mm} mm</dd>
              <dt>Netclass</dt><dd>${escapeHtml(n.netclass || "Default")}</dd>
              <dt>DiffPair</dt><dd>${escapeHtml(n.diffpair || "—")}</dd>
              <dt>Track Length</dt><dd>${n.track_length_mm.toFixed(3)} mm</dd>
              <dt>Vias / Total</dt><dd>${n.via_count} vias (${n.total_routed_length_mm.toFixed(3)} mm)</dd>
            </dl>
          </div>`);
      }
    }

    if (cards.length === 0) {
      dom.inspectorContent.innerHTML = `<div class="console-empty">Click any component, pad, track, or via on the PCB canvas to inspect its physical parameters and net connectivity.</div>`;
      return;
    }

    dom.inspectorContent.innerHTML = cards.join("");

    const zoomBtn = document.getElementById("focus-zoom-comp");
    if (zoomBtn) {
      zoomBtn.addEventListener("click", () => {
        const c = b.components.find((x) => x.path === state.selectedComponent);
        if (c && c.placement) {
          flashTargetRect({
            u0: c.placement.u - 5,
            v0: c.placement.v - 5,
            u1: c.placement.u + 5,
            v1: c.placement.v + 5,
          });
        }
      });
    }

    const useNetBtn = document.getElementById("use-net-in-router");
    if (useNetBtn && state.selectedNet) {
      useNetBtn.addEventListener("click", () => {
        document.getElementById("route-nets").value = state.selectedNet;
        document.getElementById("sec-route").open = true;
        announce(`Set router target net to ${state.selectedNet}`);
      });
    }
  }

  // CLI Console Rendering
  function renderConsole() {
    const list = [];
    if (state.activeJob) {
      list.push(state.activeJob);
    }
    for (const j of state.jobHistory) {
      if (!state.activeJob || j.id !== state.activeJob.id) {
        list.push(j);
      }
    }

    dom.consoleCount.textContent = `${list.length} ${list.length === 1 ? "run" : "runs"}`;
    dom.stopJobBtn.hidden = !state.activeJob;
    setWorkflowButtonsDisabled(Boolean(state.activeJob));

    if (list.length === 0) {
      return;
    }

    dom.consoleList.innerHTML = list
      .map((job) => {
        const dur = job.duration_ms != null ? `${job.duration_ms} ms` : "running…";
        const outBlock = job.output
          ? `<pre class="job-output">${escapeHtml(job.output)}</pre>`
          : "";
        return `
        <div class="job-entry">
          <div class="job-head">
            <code class="job-cmd">$ ${escapeHtml(job.command_display)}</code>
            <div class="job-meta">
              <span class="muted-note mono">${escapeHtml(dur)}</span>
              <span class="job-status" data-status="${escapeHtml(job.status)}">${escapeHtml(job.status)}</span>
              <button type="button" class="btn btn-subtle btn-xs" data-copy-cmd="${escapeHtml(job.command_display)}">Copy CLI</button>
            </div>
          </div>
          ${outBlock}
        </div>`;
      })
      .join("");

    dom.consoleList.querySelectorAll("[data-copy-cmd]").forEach((btn) => {
      btn.addEventListener("click", async () => {
        try {
          await navigator.clipboard.writeText(btn.dataset.copyCmd);
          btn.textContent = "Copied!";
          announce("CLI command copied to clipboard");
          setTimeout(() => {
            btn.textContent = "Copy CLI";
          }, 1200);
        } catch {
          announce("Clipboard copy failed");
        }
      });
    });
  }

  function setWorkflowButtonsDisabled(disabled) {
    document
      .querySelectorAll(".workflow-panel button:not(#stop-job-btn)")
      .forEach((b) => {
        b.disabled = disabled;
      });
  }

  // API & Live SSE Integration
  async function fetchState() {
    try {
      const res = await fetch("/api/state", { cache: "no-store" });
      const data = await res.json();
      applyServerState(data);
    } catch (err) {
      updateStatusPill("error", "Offline");
    }
  }

  function applyServerState(data) {
    state.server = data;
    state.revision = data.revision;
    state.board = data.board || null;
    state.activeJob = data.active_job || null;
    state.jobHistory = data.job_history || [];

    dom.boardPathLabel.textContent = data.board_path;
    dom.revisionBadge.textContent = `r${data.revision}`;

    if (state.activeJob) {
      updateStatusPill("running", `Running: ${state.activeJob.label}`);
    } else if (data.load_error) {
      updateStatusPill("error", "Parse Error");
    } else {
      updateStatusPill("watching", state.sseConnected ? "Watching Live" : "Connected");
    }

    if (!data.exists) {
      dom.projectName.textContent = "uninitialized";
      dom.emptyBanner.hidden = false;
      dom.emptyTitle.textContent = `Waiting for ${data.board_path}`;
      dom.emptyDesc.textContent =
        "Use '0. Setup & Kinema Sync' on the left to initialize a board, or run `kinection init` from an external agent or terminal. Changes appear automatically.";
      dom.secSetup.open = true;
    } else if (data.load_error) {
      dom.projectName.textContent = "error";
      dom.emptyBanner.hidden = false;
      dom.emptyTitle.textContent = "Board JSON Load Error";
      dom.emptyDesc.textContent = data.load_error;
    } else if (state.board) {
      dom.emptyBanner.hidden = true;
      const b = state.board;
      dom.projectName.textContent = `${b.project_name} (${b.stackup.copper_layers.length}L)`;

      // Sync inner layer toggle visibility with 2L vs 4L stackup
      const has4L = b.stackup.copper_layers.length >= 4;
      dom.layerToggles.querySelectorAll('[data-layer="In1.Cu"], [data-layer="In2.Cu"]').forEach((el) => {
        el.hidden = !has4L;
      });

      dom.kpiPlaced.textContent = `${b.metrics.placed_components} / ${b.metrics.total_components}`;
      dom.kpiRouted.textContent = `${b.metrics.fully_routed_nets} / ${b.metrics.signal_power_nets}`;
      dom.kpiCopper.textContent = `${b.metrics.total_track_length_mm.toFixed(1)} mm · ${b.metrics.total_vias} vias`;
      dom.kpiBottlenecks.textContent = `${b.estimate.deficit_cuts} cuts`;
      dom.kpiDiags.textContent = `${b.diagnostics.length}`;

      dom.tabCountDiags.textContent = `${b.diagnostics.length}`;
      dom.tabCountNets.textContent = `${b.nets.length}`;
      dom.tabCountComps.textContent = `${b.components.length}`;

      if (b.components.length === 0) {
        dom.secSetup.open = true;
      }

      if (!state.hasFittedInitial) {
        state.hasFittedInitial = true;
        fitBoard();
      }
    }

    renderConsole();
    renderInspector();
    requestRender();
  }

  function updateStatusPill(kind, text) {
    dom.liveStatusPill.dataset.state = kind;
    dom.liveStatusText.textContent = text;
  }

  function connectSse() {
    const es = new EventSource("/api/events");

    es.addEventListener("open", () => {
      state.sseConnected = true;
      if (!state.activeJob) {
        updateStatusPill("watching", "Watching Live");
      }
    });

    es.addEventListener("hello", () => {
      state.sseConnected = true;
    });

    es.addEventListener("board_changed", () => {
      fetchState();
    });

    es.addEventListener("job_started", (e) => {
      try {
        const payload = JSON.parse(e.data);
        state.activeJob = payload.job;
        updateStatusPill("running", `Running: ${payload.job.label}`);
        renderConsole();
      } catch {
        fetchState();
      }
    });

    es.addEventListener("job_output", (e) => {
      try {
        const payload = JSON.parse(e.data);
        if (state.activeJob && state.activeJob.id === payload.job_id) {
          state.activeJob.output = state.activeJob.output
            ? `${state.activeJob.output}\n${payload.line}`
            : payload.line;
          renderConsole();
        }
      } catch {
        // ignore malformed frame
      }
    });

    es.addEventListener("job_finished", () => {
      fetchState();
    });

    es.addEventListener("error", () => {
      state.sseConnected = false;
      updateStatusPill("error", "Reconnecting…");
    });
  }

  // Triggering CLI Actions
  async function triggerAction(payload) {
    try {
      const res = await fetch("/api/run", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(payload),
      });
      const json = await res.json();
      if (!json.ok) {
        window.alert(json.error || "Failed to start CLI job");
      }
    } catch (err) {
      window.alert(`Failed to communicate with local Kinection UI server: ${err}`);
    }
  }

  dom.stopJobBtn.addEventListener("click", async () => {
    await fetch("/api/stop", { method: "POST" });
  });

  function buildPlaceAutoAction() {
    const maxSecRaw = document.getElementById("place-max-seconds").value.trim();
    return {
      action: "place_auto",
      seed: Number(document.getElementById("place-seed").value) || 42,
      iters: Number(document.getElementById("place-iters").value) || 2500,
      channel_margin: Number(document.getElementById("place-margin").value) || 0.8,
      sides: document.getElementById("place-sides").value || "front",
      max_seconds: maxSecRaw ? Number(maxSecRaw) : null,
      only_unplaced: document.getElementById("place-only-unplaced").checked,
      patterns: document.getElementById("place-patterns").value.trim() || "*",
    };
  }

  function buildFanoutAction() {
    return {
      action: "fanout",
      stub_width: Number(document.getElementById("fanout-width").value) || 0.3,
      via_pitch: Number(document.getElementById("fanout-pitch").value) || 0.85,
      no_under_body: false,
    };
  }

  function buildRouteAutoAction() {
    const maxSecRaw = document.getElementById("route-max-seconds").value.trim();
    const shoveRaw = document.getElementById("route-shove-depth").value.trim();
    const parsedShove = Number(shoveRaw);
    const shoveDepth =
      shoveRaw !== "" && Number.isFinite(parsedShove) && parsedShove >= 0
        ? Math.floor(parsedShove)
        : 6;
    return {
      action: "route_auto",
      nets: document.getElementById("route-nets").value.trim() || "*",
      group: "auto",
      phase: 1,
      iters: Number(document.getElementById("route-iters").value) || 40,
      via_cost: Number(document.getElementById("route-via-cost").value) || 12.0,
      shove_depth: shoveDepth,
      max_seconds: maxSecRaw ? Number(maxSecRaw) : null,
      ripup_unlocked: document.getElementById("route-ripup").checked,
      lock: document.getElementById("route-lock").checked,
    };
  }

  function buildPourAction() {
    const spRaw = document.getElementById("pour-stitch").value.trim();
    return {
      action: "pour",
      net: document.getElementById("pour-net").value.trim() || "GND",
      layers: document.getElementById("pour-layers").value.trim() || null,
      inset: Number(document.getElementById("pour-inset").value) || 0.35,
      stitch_pitch: spRaw ? Number(spRaw) : null,
      no_stitch: false,
    };
  }

  document.getElementById("btn-run-init").addEventListener("click", () => {
    triggerAction({
      action: "init",
      name: document.getElementById("init-name").value.trim() || "kinection_board",
      layers: Number(document.getElementById("init-layers").value) || 2,
      preset: document.getElementById("init-preset").value,
      overwrite: document.getElementById("init-overwrite").checked,
    });
  });

  document.getElementById("btn-run-outline").addEventListener("click", () => {
    const rad = Number(document.getElementById("outline-radius").value);
    triggerAction({
      action: "outline",
      rect: document.getElementById("outline-rect").value.trim(),
      radius: rad > 0 ? rad : null,
    });
  });

  document.getElementById("btn-run-sync").addEventListener("click", () => {
    const sp = document.getElementById("sync-search").value.trim();
    triggerAction({
      action: "sync",
      ir: document.getElementById("sync-ir").value.trim() || null,
      kinema_toml: document.getElementById("sync-toml").value.trim() || null,
      search_paths: sp ? sp.split(",").map((s) => s.trim()) : [],
    });
  });

  document.getElementById("btn-run-place-auto").addEventListener("click", () => {
    triggerAction(buildPlaceAutoAction());
  });

  document.getElementById("btn-run-estimate").addEventListener("click", () => {
    triggerAction({ action: "estimate" });
  });

  document.getElementById("btn-run-fanout").addEventListener("click", () => {
    triggerAction(buildFanoutAction());
  });

  document.getElementById("btn-run-route-auto").addEventListener("click", () => {
    triggerAction(buildRouteAutoAction());
  });

  document.getElementById("btn-run-route-clear").addEventListener("click", () => {
    triggerAction({
      action: "route_clear",
      nets: document.getElementById("route-nets").value.trim() || "*",
      include_locked: false,
    });
  });

  document.getElementById("btn-run-tune").addEventListener("click", () => {
    triggerAction({
      action: "route_tune",
      nets: document.getElementById("tune-target").value.trim() || null,
      max_amplitude: Number(document.getElementById("tune-amp").value) || 3.0,
      pitch: 0.8,
    });
  });

  document.getElementById("btn-run-pour").addEventListener("click", () => {
    triggerAction(buildPourAction());
  });

  document.getElementById("btn-run-cleanup").addEventListener("click", () => {
    triggerAction({ action: "cleanup" });
  });

  document.getElementById("btn-run-silk").addEventListener("click", () => {
    triggerAction({ action: "silk", auto: true, overwrite: false });
  });

  document.getElementById("btn-run-export").addEventListener("click", () => {
    triggerAction({
      action: "export_kicad",
      output: document.getElementById("kicad-output").value.trim() || "board.kicad_pcb",
      write_rules: true,
    });
  });

  document.getElementById("btn-run-drc").addEventListener("click", () => {
    triggerAction({
      action: "drc",
      kicad_pcb: document.getElementById("kicad-output").value.trim() || null,
      no_refill: false,
    });
  });

  document.getElementById("btn-snap-save").addEventListener("click", () => {
    triggerAction({
      action: "snapshot_save",
      name: document.getElementById("snapshot-name").value.trim(),
    });
  });

  document.getElementById("btn-snap-restore").addEventListener("click", () => {
    triggerAction({
      action: "snapshot_restore",
      name: document.getElementById("snapshot-name").value.trim(),
    });
  });

  document.getElementById("run-full-pipeline-btn").addEventListener("click", () => {
    triggerAction({
      pipeline: [
        buildPlaceAutoAction(),
        buildFanoutAction(),
        buildRouteAutoAction(),
        buildPourAction(),
        { action: "cleanup" },
        { action: "silk", auto: true, overwrite: false },
      ],
    });
  });

  // Boot
  resizeCanvas();
  updateHudZoom();
  fetchState();
  connectSse();
})();
