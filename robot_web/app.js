// --- Configuration ---
const PARTICLE_COUNT = 15000;
const AUTO_ADMIN_MODE = false;
const ADMIN_AUTO_DELAY_MS = 500;
const AUTO_HAND_TRACKING = true;
const STATUS_POLL_INTERVAL_MS = 700;
const ACTIVE_HAND_TIMEOUT_MS = 3000;
const ACTIVE_HAND_MATCH_THRESHOLD = 0.26;
const DWELL_CLICK_MS = 800; //한국인의 빨리빨리가 필요하다면 더 줄이세요~~
const DWELL_COOLDOWN_MS = 900;
const WAKE_LISTENING_MS = 5000;
const DEFAULT_MORPH_SPEED = 0.1;
const SPHERE_SHELL_RADIUS = 1.52;
const SPHERE_SHELL_THICKNESS = 0.16;
const WAKE_SHELL_RADIUS = 1.58;
const WAKE_SHELL_WOBBLE = 0.24;
const BASE_PARTICLE_COLOR = "#3296ff";
const HOVER_PARTICLE_COLOR = "#7896ff";
const HOVER_ZONE_DWELL_MS = 2000;
const HOVER_ZONE_COOLDOWN_MS = 900;
let currentTemplate = 'fireworks';
let targetColor = new THREE.Color(BASE_PARTICLE_COLOR);
let wakePulseUntil = 0;
let wakeRestoreTimer = null;
let lastWakeEventId = 0;
let wakeAudioContext = null;
let hasReceivedInitialStatus = false;
let morphSpeed = DEFAULT_MORPH_SPEED;
let hoverModeActive = false;
let hoverModeActivatedAt = 0;
let hoverZoneArmedAt = 0;
let hoverZoneNeedsExit = false;
let lastHoverZoneToggleAt = 0;
let hoverNoticeTimer = null;
let adminMode = false;
let handTrackingStarted = false;
let handTrackingStarting = false;
let cameraUtils = null;
let activeHand = null;
let activeHandStatus = "searching";
let hoverTarget = null;
let hoverStartedAt = 0;
let lastDwellClickAt = 0;
let debugWindow = null;
let debugCanvas = null;
let debugCtx = null;
let debugAnimationFrame = null;
let lastHandDebugResults = null;
let lastSpokenVoiceSignature = "";
let lastSpokenRobotSignature = "";
let ttsPlaybackChain = Promise.resolve();
let ttsCaptionTimer = null;
let sortCompletedIds = new Set();
let prevSortCurrentId = null;
let prevSortActive = false;
// motion 진입 시점 — bbox grace fade-out (5초간 유지 후 사라짐).
let motionStartedAt = 0;
const BBOX_GRACE_MS = 5000;
// 마지막 non-empty detection 캐시 — STOP 직후 YOLO가 0 objects 반환해도 stale bbox 유지.
let lastNonEmptyVisionObjects = [];

// 5-enum 마이그레이션 (INTERFACES.md §3 + integration_node 24ba107c):
// 이전: sort_requested/sorting/sort_item_ready/sort_item_done/moving/picking/placing
// 현재: state ∈ {idle, moving, picking, placing, error} + phase 서브상태
// sort 진행 = state가 motion 중 (idle/error 아님). phase는 세분 정보용.
const SORT_ACTIVE_STATES = new Set(["moving", "picking", "placing"]);

function isSortInProgressState(state) {
    return SORT_ACTIVE_STATES.has(state);
}

function updateSortProgress(robot) {
    const state = robot && robot.state;
    const sortActive = isSortInProgressState(state);
    const currentId = (robot && robot.current_target_id) || null;

    if (sortActive && !prevSortActive) {
        sortCompletedIds = new Set();
        prevSortCurrentId = null;
        // motion 진입 시점 기록 — bbox 5초 grace.
        motionStartedAt = Date.now();
        // grace 만료 즉시 bbox 제거 (다음 poll 700ms 기다리지 않음).
        setTimeout(() => renderDetectionMap(), BBOX_GRACE_MS + 50);
    }

    if (sortActive && currentId !== prevSortCurrentId) {
        if (prevSortCurrentId) sortCompletedIds.add(prevSortCurrentId);
        prevSortCurrentId = currentId;
    }

    if (!sortActive && prevSortActive) {
        if (prevSortCurrentId) sortCompletedIds.add(prevSortCurrentId);
        prevSortCurrentId = null;
    }

    prevSortActive = sortActive;
}
const handConnectionsFallback = [
    [0, 1], [1, 2], [2, 3], [3, 4],
    [0, 5], [5, 6], [6, 7], [7, 8],
    [5, 9], [9, 10], [10, 11], [11, 12],
    [9, 13], [13, 14], [14, 15], [15, 16],
    [13, 17], [0, 17], [17, 18], [18, 19], [19, 20]
];

const initialVisionState = {
    topic: "/vision/detected_objects",
    timestamp: null,
    total_count: 0,
    objects: []
};

const initialCommandState = {
    topic: "/system/command",
    command_id: null,
    raw_text: "",
    action: null,
    primary_criteria: null,
    targets: [],
    destinations: {}
};

const initialRobotState = {
    topic: "/robot/status",
    timestamp: null,
    state: "idle",
    current_target_id: null,
    task_progress: { current: 0, total: 0 },
    message: "비전/명령 입력을 기다리는 중입니다.",
    raw_text: ""
};

let appState = normalizeAppState({
    vision: initialVisionState,
    command: initialCommandState,
    robot: initialRobotState
});
let remainingSnapshot = null;

function normalizeVisionData(rawVision) {
    const objects = Array.isArray(rawVision?.objects) ? rawVision.objects : [];
    const imageWidth = rawVision?.image_width || rawVision?.width || rawVision?.frame_width || 640;
    const imageHeight = rawVision?.image_height || rawVision?.height || rawVision?.frame_height || 480;
    return {
        topic: rawVision?.topic || "/vision/detected_objects",
        timestamp: rawVision?.timestamp || new Date().toISOString(),
        frame_id: rawVision?.frame_id || "camera_depth_optical_frame",
        image_width: imageWidth,
        image_height: imageHeight,
        total_count: Number.isFinite(rawVision?.total_count) ? rawVision.total_count : objects.length,
        objects: objects.map((object, index) => normalizeVisionObject(object, index, imageWidth, imageHeight))
    };
}

function normalizeVisionObject(object, index, imageWidth, imageHeight) {
    const bbox = normalizeBbox(object.bbox, object.bbox_mode || object.bbox_format, imageWidth, imageHeight);
    const pixel = object.pixel || {};
    return {
        id: object.id || object.track_id || `obj_${String(index + 1).padStart(3, "0")}`,
        category: object.category || object.class_name || object.label || "unknown",
        name: object.name || null,
        class_name: object.class_name || object.label || null,
        color: object.color ?? null,
        shape: object.shape ?? null,
        confidence: object.confidence ?? object.conf ?? object.score ?? null,
        bbox,
        pixel,
        depth_mm: object.depth_mm ?? object.depth ?? null,
        coordinate_frame: object.coordinate_frame || object.frame_id || null,
        coordinate_unit: object.coordinate_unit || object.unit || null,
        coordinates: {
            x: object.coordinates?.x ?? object.x ?? object.center_x ?? pixel.x ?? bbox?.cx ?? 0,
            y: object.coordinates?.y ?? object.y ?? object.center_y ?? pixel.y ?? bbox?.cy ?? 0,
            z: object.coordinates?.z ?? object.z ?? object.depth ?? object.depth_mm ?? 0
        }
    };
}

function normalizeBbox(rawBbox, rawMode, imageWidth, imageHeight) {
    if (!rawBbox) return null;
    const mode = String(rawMode || "").toLowerCase();
    let xMin;
    let yMin;
    let xMax;
    let yMax;

    if (Array.isArray(rawBbox)) {
        const [a, b, c, d] = rawBbox.map(Number);
        if (mode.includes("xywh") || mode.includes("width")) {
            xMin = a;
            yMin = b;
            xMax = a + c;
            yMax = b + d;
        } else {
            xMin = a;
            yMin = b;
            xMax = c;
            yMax = d;
        }
    } else {
        const box = rawBbox;
        xMin = Number(box.x_min ?? box.x1 ?? box.left ?? box.x ?? 0);
        yMin = Number(box.y_min ?? box.y1 ?? box.top ?? box.y ?? 0);
        xMax = Number(box.x_max ?? box.x2 ?? box.right ?? (xMin + Number(box.width ?? box.w ?? 0)));
        yMax = Number(box.y_max ?? box.y2 ?? box.bottom ?? (yMin + Number(box.height ?? box.h ?? 0)));
        if ((box.cx ?? box.center_x) != null && (box.width ?? box.w) != null) {
            const cx = Number(box.cx ?? box.center_x);
            const width = Number(box.width ?? box.w);
            xMin = cx - width / 2;
            xMax = cx + width / 2;
        }
        if ((box.cy ?? box.center_y) != null && (box.height ?? box.h) != null) {
            const cy = Number(box.cy ?? box.center_y);
            const height = Number(box.height ?? box.h);
            yMin = cy - height / 2;
            yMax = cy + height / 2;
        }
    }

    if ([xMin, yMin, xMax, yMax].some((value) => !Number.isFinite(value))) return null;
    if (xMax <= 1 && yMax <= 1) {
        xMin *= imageWidth;
        xMax *= imageWidth;
        yMin *= imageHeight;
        yMax *= imageHeight;
    }
    xMin = Math.max(0, Math.min(imageWidth, xMin));
    xMax = Math.max(0, Math.min(imageWidth, xMax));
    yMin = Math.max(0, Math.min(imageHeight, yMin));
    yMax = Math.max(0, Math.min(imageHeight, yMax));
    const normalized = {
        x: xMin,
        y: yMin,
        width: Math.max(0, xMax - xMin),
        height: Math.max(0, yMax - yMin),
        cx: xMin + Math.max(0, xMax - xMin) / 2,
        cy: yMin + Math.max(0, yMax - yMin) / 2
    };
    if (!Array.isArray(rawBbox) && Array.isArray(rawBbox.points) && rawBbox.points.length >= 3) {
        normalized.points = rawBbox.points
            .map((p) => ({ x: Number(p.x), y: Number(p.y) }))
            .filter((p) => Number.isFinite(p.x) && Number.isFinite(p.y));
        if (normalized.points.length < 3) delete normalized.points;
    }
    if (!Array.isArray(rawBbox) && rawBbox.angle_deg != null) {
        const angle = Number(rawBbox.angle_deg);
        if (Number.isFinite(angle)) normalized.angle_deg = angle;
    }
    return normalized;
}

function normalizeCommandData(rawCommand) {
    return {
        topic: rawCommand?.topic || "/system/command",
        command_id: rawCommand?.command_id || "cmd_unknown",
        raw_text: rawCommand?.raw_text || "",
        action: rawCommand?.action || "sort",
        primary_criteria: rawCommand?.primary_criteria ?? "shape",
        targets: Array.isArray(rawCommand?.targets) ? rawCommand.targets : ["bolt", "nut", "tool"],
        exclude: Array.isArray(rawCommand?.exclude) ? rawCommand.exclude : [],
        destinations: rawCommand?.destinations || {}
    };
}

function normalizeRobotStatus(rawRobot) {
    const progress = rawRobot?.task_progress || {};
    return {
        topic: rawRobot?.topic || "/robot/status",
        timestamp: rawRobot?.timestamp || new Date().toISOString(),
        state: rawRobot?.state || rawRobot?.robot_state || "idle",
        // 5-enum 보조 필드 (INTERFACES.md §3) — robot_motion_node가 publish.
        phase: rawRobot?.phase || null,
        error: rawRobot?.error || null,
        current_target_id: rawRobot?.current_target_id || rawRobot?.target_id || null,
        target: rawRobot?.target || null,
        target_pose_preview: rawRobot?.target_pose_preview || null,
        task_progress: {
            current: Number.isFinite(progress.current) ? progress.current : 0,
            total: Number.isFinite(progress.total) ? progress.total : 0
        },
        message: rawRobot?.message || "",
        raw_text: rawRobot?.raw_text || ""
    };
}

function normalizeVoiceState(rawVoice) {
    return {
        topic: rawVoice?.topic || "/voice/wake_word",
        timestamp: rawVoice?.timestamp || null,
        state: rawVoice?.state || "idle",
        event_id: Number.isFinite(Number(rawVoice?.event_id)) ? Number(rawVoice.event_id) : 0,
        wake_word: rawVoice?.wake_word || null,
        confidence: rawVoice?.confidence ?? null,
        transcript: rawVoice?.transcript || "",
        command_id: rawVoice?.command_id || "",
        error: rawVoice?.error || ""
    };
}

function normalizeAppState(rawState) {
    return {
        vision: normalizeVisionData(rawState?.vision),
        command: normalizeCommandData(rawState?.command),
        robot: normalizeRobotStatus(rawState?.robot),
        voice: normalizeVoiceState(rawState?.voice),
        connection: rawState?.connection || null
    };
}

async function playTts(text) {
    const phrase = String(text || "").trim();
    if (!phrase) return;
    showTtsCaption(phrase);

    ttsPlaybackChain = ttsPlaybackChain
        .catch(() => {})
        .then(async () => {
            const response = await fetch("/api/tts", {
                method: "POST",
                headers: { "Content-Type": "application/json" },
                body: JSON.stringify({ text: phrase }),
            });
            if (!response.ok) throw new Error(`TTS failed: ${response.status}`);
            const blob = await response.blob();
            const url = URL.createObjectURL(blob);
            try {
                const audio = new Audio(url);
                await audio.play();
                await new Promise((resolve) => {
                    audio.onended = resolve;
                    audio.onerror = resolve;
                    window.setTimeout(resolve, 8000);
                });
            } finally {
                URL.revokeObjectURL(url);
            }
        })
        .catch((error) => {
            console.warn("TTS playback skipped:", error);
        });
}

function showTtsCaption(text) {
    const caption = document.getElementById("ttsCaption");
    if (!caption) return;

    caption.textContent = text;
    caption.classList.add("visible");
    if (ttsCaptionTimer) window.clearTimeout(ttsCaptionTimer);
    const visibleMs = Math.max(2400, Math.min(6000, String(text).length * 150));
    ttsCaptionTimer = window.setTimeout(() => {
        caption.classList.remove("visible");
        ttsCaptionTimer = null;
    }, visibleMs);
}

function getVoiceReply(voice) {
    if (voice.state === "error") return "다시 말씀해주세요.";
    return null;
}

function getRobotReply(robot) {
    if (!robot?.state) return null;
    // 5-enum 매핑 (INTERFACES.md §3 부록 A):
    //   target_preview  → state=idle, phase=target_preview
    //   target_locked   → state=moving, phase=approach_planned (시점)
    //   waiting_target  → state=idle, phase=waiting_target
    //   picked          → state=idle, phase=picked
    //   target_pose_error → state=error, error.type=target_pose
    const phase = robot.phase;
    if (robot.state === "idle" && phase === "target_preview") return robot.message || "어떻게 해드릴까요?";
    if (robot.state === "moving" && phase === "approach_planned") return "대상을 잡겠습니다.";
    if (robot.state === "idle" && phase === "waiting_target") return robot.message || "조건에 맞는 대상을 찾는 중입니다.";
    if (robot.state === "idle" && phase === "picked") return "집기 완료했습니다.";
    if (robot.state === "idle" && phase === "info_response") return robot.message;
    if (robot.state === "error") return robot.message || "로봇 동작 중 오류가 발생했습니다.";
    return null;
}

function maybeSpeakState(state) {
    const voiceSignature = `${state.voice.event_id}:${state.voice.state}:${state.voice.command_id || ""}:${state.voice.error || ""}`;
    const voiceReply = getVoiceReply(state.voice);
    if (voiceReply && voiceSignature !== lastSpokenVoiceSignature) {
        lastSpokenVoiceSignature = voiceSignature;
        playTts(voiceReply);
    }

    const robotSignature = [
        state.robot.state,
        state.robot.current_target_id || "",
        state.robot.message || "",
        state.robot.raw_text || "",
    ].join("|");
    const robotReply = getRobotReply(state.robot);
    if (robotReply && robotSignature !== lastSpokenRobotSignature) {
        lastSpokenRobotSignature = robotSignature;
        playTts(robotReply);
    }
}

function applyAppState(nextState) {
    const normalizedState = normalizeAppState(nextState);
    const wakeEventId = normalizedState.voice.event_id;
    const wasInitialized = hasReceivedInitialStatus;
    const shouldTriggerWake =
        hasReceivedInitialStatus &&
        wakeEventId &&
        wakeEventId !== lastWakeEventId;

    lastWakeEventId = wakeEventId || 0;
    hasReceivedInitialStatus = true;
    syncRemainingSnapshot(normalizedState);
    appState = normalizedState;
    updateSortProgress(normalizedState.robot);
    if (typeof nextState?.mic_muted === "boolean") updateMicButton(nextState.mic_muted);
    if (shouldTriggerWake) onWakeWordDetected(normalizedState.voice);
    if (wasInitialized) maybeSpeakState(normalizedState);
    if (adminMode) renderAdminHud();
    renderShortageModal(normalizedState);
}

function renderShortageModal(state) {
    const modal = document.getElementById("shortageModal");
    if (!modal) return;
    const robot = state?.robot || {};
    const preview = robot.target_pose_preview || {};
    const shortages = preview.shortages || [];
    if (robot.state !== "sort_pending_items" || shortages.length === 0) {
        modal.hidden = true;
        return;
    }
    const list = document.getElementById("shortageList");
    if (list) {
        list.innerHTML = shortages.map((s) => {
            const sel = (s.selector || "?").replaceAll("_", " ");
            return `<div class="shortage-row"><span>${escapeHtml(sel)}</span><strong>${s.deficit}개 부족 (${s.matched}/${s.required})</strong></div>`;
        }).join("");
    }
    modal.hidden = false;
}

async function cancelPendingSort() {
    try {
        await fetch("/api/command", {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify({ action: "stop", raw_text: "정지", targets: [], exclude: [], keep: [] })
        });
    } catch (e) {
        console.error("cancelPendingSort failed", e);
    }
}

async function submitOperatorCommand() {
    const input = document.getElementById("commandInput");
    const sendBtn = document.getElementById("commandSend");
    if (!input) return;
    const text = (input.value || "").trim();
    if (!text) return;
    if (sendBtn) sendBtn.disabled = true;
    try {
        const res = await fetch("/api/command", {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify({ text })
        });
        const data = await res.json().catch(() => ({}));
        if (res.ok && data.ok) {
            input.value = "";
        } else {
            console.error("operator command failed", data.error || res.status);
            input.classList.add("input-error");
            setTimeout(() => input.classList.remove("input-error"), 1500);
        }
    } catch (e) {
        console.error("submitOperatorCommand failed", e);
    } finally {
        if (sendBtn) sendBtn.disabled = false;
    }
}

document.addEventListener("DOMContentLoaded", () => {
    const input = document.getElementById("commandInput");
    if (!input) return;
    input.addEventListener("keydown", (e) => {
        if (e.key === "Enter" && !e.isComposing) {
            e.preventDefault();
            submitOperatorCommand();
        }
    });
});

async function pollStatusOnce() {
    try {
        const response = await fetch("/api/status", { cache: "no-store" });
        if (!response.ok) return;
        const nextState = await response.json();
        applyAppState(nextState);
    } catch (error) {
        // Static-file mode has no /api/status. Keep the local mock state.
    }
}

// --- Three.js Setup ---
const scene = new THREE.Scene();
const camera = new THREE.PerspectiveCamera(75, window.innerWidth / window.innerHeight, 0.1, 1000);
const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
renderer.setSize(window.innerWidth, window.innerHeight);
document.body.appendChild(renderer.domElement);

camera.position.z = 5;

// Particles
const geometry = new THREE.BufferGeometry();
const positions = new Float32Array(PARTICLE_COUNT * 3);
const originalPositions = new Float32Array(PARTICLE_COUNT * 3);
const velocities = new Float32Array(PARTICLE_COUNT * 3);

for (let i = 0; i < PARTICLE_COUNT; i++) {
    positions[i * 3] = (Math.random() - 0.5) * 10;
    positions[i * 3 + 1] = (Math.random() - 0.5) * 10;
    positions[i * 3 + 2] = (Math.random() - 0.5) * 10;
}

geometry.setAttribute('position', new THREE.BufferAttribute(positions, 3));
const material = new THREE.PointsMaterial({
    size: 0.02,
    color: targetColor,
    transparent: true,
    opacity: 0.8,
    blending: THREE.AdditiveBlending
});

const particleSystem = new THREE.Points(geometry, material);
scene.add(particleSystem);

// --- Template Generators ---
function setTemplate(name) {
    currentTemplate = name;
    document.querySelectorAll('button').forEach(b => b.classList.remove('active'));
    const activeButton = document.getElementById('btn-' + name);
    if (activeButton) activeButton.classList.add('active');
    
    const pos = geometry.attributes.position.array;
    for (let i = 0; i < PARTICLE_COUNT; i++) {
        let x, y, z;
        const t = Math.random() * Math.PI * 2;
        const u = Math.random() * Math.PI * 2;

        if (name === 'hearts') {
            // Parametric Heart
            const r = 0.15;
            x = 16 * Math.pow(Math.sin(t), 3) * r;
            y = (13 * Math.cos(t) - 5 * Math.cos(2*t) - 2 * Math.cos(3*t) - Math.cos(4*t)) * r;
            z = (Math.random() - 0.5) * 0.5;
        } else if (name === 'flowers') {
            // Rose Curve
            const k = 5;
            const r = Math.cos(k * t) * 2;
            x = r * Math.cos(t);
            y = r * Math.sin(t);
            z = (Math.random() - 0.5) * 0.5;
        } else if (name === 'saturn') {
            if (i < PARTICLE_COUNT * 0.3) {
                // Planet
                const r = 1.0;
                const phi = Math.acos(-1 + (2 * i) / (PARTICLE_COUNT * 0.3));
                const theta = Math.sqrt(PARTICLE_COUNT * 0.3 * Math.PI) * phi;
                x = r * Math.sin(phi) * Math.cos(theta);
                y = r * Math.sin(phi) * Math.sin(theta);
                z = r * Math.cos(phi);
            } else {
                // Rings
                const innerR = 1.5, outerR = 2.5;
                const r = innerR + Math.random() * (outerR - innerR);
                x = r * Math.cos(t);
                y = r * Math.sin(t) * 0.2; // Tilt
                z = r * Math.sin(t);
            }
        } else if (name === 'fireworks') {
            const capBias = Math.random();
            const pole = Math.random() < 0.5 ? 1 : -1;
            const cosPhi = capBias < 0.26
                ? pole * (0.72 + Math.random() * 0.26)
                : Math.random() * 2 - 1;
            const phi = Math.acos(THREE.MathUtils.clamp(cosPhi, -1, 1));
            const r = SPHERE_SHELL_RADIUS + (Math.random() - 0.5) * SPHERE_SHELL_THICKNESS;
            x = r * Math.sin(phi) * Math.cos(t);
            y = r * Math.cos(phi) * 0.92;
            z = r * Math.sin(phi) * Math.sin(t) * 0.82;
        } else if (name === 'wake_activated') {
            const cosPhi = Math.random() * 2 - 1;
            const phi = Math.acos(cosPhi);
            const folds = Math.sin(t * 4.0 + cosPhi * 5.2) * 0.12 + Math.sin(t * 9.0 - cosPhi * 3.4) * 0.06;
            const r = WAKE_SHELL_RADIUS + folds + (Math.random() - 0.5) * 0.12;
            x = r * Math.sin(phi) * Math.cos(t);
            y = r * Math.cos(phi) * 0.9;
            z = r * Math.sin(phi) * Math.sin(t) * 0.72;
        } else if (name === 'hud') {
            const lane = i % 7;
            const p = Math.random();
            if (lane === 0) {
                x = -3.8 + p * 7.6;
                y = 2.0 + (Math.random() - 0.5) * 0.08;
                z = (Math.random() - 0.5) * 0.1;
            } else if (lane === 1) {
                x = -3.8 + p * 7.6;
                y = -2.0 + (Math.random() - 0.5) * 0.08;
                z = (Math.random() - 0.5) * 0.1;
            } else if (lane === 2) {
                x = -3.15 + (Math.random() - 0.5) * 0.08;
                y = -1.5 + p * 2.8;
                z = (Math.random() - 0.5) * 0.1;
            } else if (lane === 3) {
                x = 3.15 + (Math.random() - 0.5) * 0.08;
                y = -1.5 + p * 2.8;
                z = (Math.random() - 0.5) * 0.1;
            } else {
                const radius = 0.65 + Math.random() * 0.9;
                x = Math.cos(t) * radius;
                y = Math.sin(t) * radius;
                z = (Math.random() - 0.5) * 0.22;
            }
        } else { // Blackhole
            const r = 2.0 / (Math.random() + 0.1);
            x = r * Math.cos(t);
            y = r * Math.sin(t);
            z = (Math.random() - 0.5) * 0.1;
        }

        originalPositions[i * 3] = x;
        originalPositions[i * 3 + 1] = y;
        originalPositions[i * 3 + 2] = z;
    }
}

function updateColor(hex) {
    targetColor.set(hex);
    material.color.copy(targetColor);
    const colorInput = document.getElementById("colorInput");
    if (colorInput && colorInput.value !== hex) colorInput.value = hex;
}

function getCurrentModeColor() {
    return hoverModeActive ? HOVER_PARTICLE_COLOR : BASE_PARTICLE_COLOR;
}

function playWakeDing() {
    try {
        const AudioContext = window.AudioContext || window.webkitAudioContext;
        if (!AudioContext) return;
        wakeAudioContext = wakeAudioContext || new AudioContext();
        if (wakeAudioContext.state === "suspended") wakeAudioContext.resume();

        const now = wakeAudioContext.currentTime;
        const masterGain = wakeAudioContext.createGain();
        const compressor = wakeAudioContext.createDynamicsCompressor();
        const filter = wakeAudioContext.createBiquadFilter();
        const delay = wakeAudioContext.createDelay(0.18);
        const feedback = wakeAudioContext.createGain();
        const echoGain = wakeAudioContext.createGain();

        compressor.threshold.setValueAtTime(-18, now);
        compressor.knee.setValueAtTime(18, now);
        compressor.ratio.setValueAtTime(5, now);
        compressor.attack.setValueAtTime(0.004, now);
        compressor.release.setValueAtTime(0.16, now);
        filter.type = "lowpass";
        filter.frequency.setValueAtTime(4400, now);
        filter.Q.setValueAtTime(0.55, now);
        delay.delayTime.setValueAtTime(0.075, now);
        feedback.gain.setValueAtTime(0.2, now);
        echoGain.gain.setValueAtTime(0.24, now);

        masterGain.gain.setValueAtTime(0.0001, now);
        masterGain.gain.linearRampToValueAtTime(0.34, now + 0.04);
        masterGain.gain.exponentialRampToValueAtTime(0.0001, now + 0.72);

        filter.connect(masterGain);
        filter.connect(delay);
        delay.connect(feedback);
        feedback.connect(delay);
        delay.connect(echoGain);
        echoGain.connect(masterGain);
        masterGain.connect(compressor);
        compressor.connect(wakeAudioContext.destination);

        [
            { frequency: 587.33, start: 0.0, duration: 0.34, level: 0.95 },
            { frequency: 880.0, start: 0.055, duration: 0.42, level: 0.62 },
            { frequency: 1174.66, start: 0.13, duration: 0.36, level: 0.38 },
        ].forEach(({ frequency, start, duration, level }) => {
            const oscillator = wakeAudioContext.createOscillator();
            const gain = wakeAudioContext.createGain();
            oscillator.type = "sine";
            oscillator.frequency.setValueAtTime(frequency, now + start);
            oscillator.frequency.exponentialRampToValueAtTime(frequency * 1.018, now + start + duration);
            gain.gain.setValueAtTime(0.0001, now + start);
            gain.gain.linearRampToValueAtTime(level, now + start + 0.025);
            gain.gain.exponentialRampToValueAtTime(0.0001, now + start + duration);
            oscillator.connect(gain);
            gain.connect(filter);
            oscillator.start(now + start);
            oscillator.stop(now + start + duration + 0.04);
        });
    } catch (error) {
        console.warn("Wake ding skipped:", error);
    }
}

function updateMicButton(muted) {
    // Mic 잠금 표시는 Voice pill 자체 스타일로 통합 — 별도 토글 버튼 없음.
    // .mic-locked 클래스로 빨간 테두리 + 🔇 prefix.
    const pill = document.getElementById("voiceStatusPill");
    if (!pill) return;
    pill.classList.toggle("mic-locked", !!muted);
    pill.title = muted
        ? "🔇 마이크 잠금됨 — 클릭 시 해제"
        : "🎤 마이크 활성 — 클릭 시 잠금 (로봇 동작 중 wake word 오작동 방지)";
}

function onMicLockButton() {
    const pill = document.getElementById("voiceStatusPill");
    if (pill) pill.disabled = true;
    fetch("/api/mic", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ toggle: true }),
    })
        .then((res) => res.json())
        .then((data) => {
            console.log("[MIC LOCK] response:", data);
            updateMicButton(data.mic_muted);
        })
        .catch((err) => {
            console.error("[MIC LOCK] failed:", err);
        })
        .finally(() => {
            if (pill) pill.disabled = false;
        });
}

function onStopButton() {
    // 음성 "두비야 멈춰"와 동등 — /system/command action=stop 즉시 발행.
    // robot_action/sort_node가 multi-threaded callback으로 motion 도중에도
    // 즉시 abort + HOME 복귀.
    const btn = document.getElementById("btn-stop");
    if (btn) {
        btn.disabled = true;
        btn.textContent = "⏹ STOPPING…";
    }
    fetch("/api/stop", { method: "POST", headers: { "Content-Type": "application/json" } })
        .then((res) => res.json())
        .then((data) => {
            console.log("[STOP] response:", data);
        })
        .catch((err) => {
            console.error("[STOP] failed:", err);
        })
        .finally(() => {
            window.setTimeout(() => {
                if (btn) {
                    btn.disabled = false;
                    btn.textContent = "⏹ STOP";
                }
            }, 1500);
        });
}

function onWakeWordDetected(voiceEvent = {}) {
    const voiceStatus = document.getElementById("voiceStatus");
    if (voiceStatus) voiceStatus.textContent = "listening";
    playWakeDing();
    document.body.classList.add("voice-awake");
    wakePulseUntil = performance.now() + WAKE_LISTENING_MS;
    updateColor(getCurrentModeColor());
    setTemplate("wake_activated");
    particleSystem.visible = true;

    if (wakeRestoreTimer) window.clearTimeout(wakeRestoreTimer);
    wakeRestoreTimer = window.setTimeout(() => {
        document.body.classList.remove("voice-awake");
        wakeRestoreTimer = null;
        if (adminMode) particleSystem.visible = false;
        if (voiceStatus) voiceStatus.textContent = voiceEvent.state === "detected" ? "heard" : "idle";
        updateColor(getCurrentModeColor());
        setTemplate("fireworks");
        window.setTimeout(() => {
            if (voiceStatus && voiceStatus.textContent === "heard") voiceStatus.textContent = "idle";
        }, 900);
    }, WAKE_LISTENING_MS);
}

function getWakePulseMultiplier(now) {
    if (now >= wakePulseUntil) return 1.0;
    return 1.0;
}

function syncVoiceStatus() {
    const voiceStatus = document.getElementById("voiceStatus");
    if (!voiceStatus || !appState?.voice) return;
    if (performance.now() < wakePulseUntil) return;
    voiceStatus.textContent = appState.voice.state || "idle";
}

function updateConnectionPills(connection) {
    const robotEl = document.getElementById("robotConnection");
    const robotPill = document.getElementById("robotConnectionPill");
    const depthEl = document.getElementById("depthCameraConnection");
    const depthPill = document.getElementById("depthCameraPill");
    const conn = connection || {};

    if (robotEl && robotPill) {
        const sim = conn.sim_active === true;
        const ok = conn.robot_connected === true || sim;
        const known = conn.robot_connected === true || conn.robot_connected === false || sim;
        // SIM 활성 시 'Gazebo' 표시 (real heartbeat 무관) — server.py /clock 토픽으로 감지.
        robotEl.textContent = sim ? "Gazebo" : !known ? "Unknown" : ok ? "Connected" : "Disconnected";
        robotPill.classList.toggle("status-ok", ok);
        robotPill.classList.toggle("status-bad", known && !ok && !sim);
        const age = conn.robot_heartbeat_age_sec;
        const topic = conn.robot_heartbeat_topic || "/joint_states";
        robotPill.title = sim
            ? `Gazebo 시뮬 활성 — /gz/joint_states 수신 ${conn.sim_heartbeat_age_sec ?? "?"}s 전`
            : age == null
                ? `Waiting for heartbeat on ${topic}`
                : `Last heartbeat ${age}s ago on ${topic}`;
    }

    if (depthEl && depthPill) {
        const ok = conn.depth_camera_online === true;
        const known = conn.depth_camera_online === true || conn.depth_camera_online === false;
        depthEl.textContent = !known ? "Unknown" : ok ? "Online" : "Offline";
        depthPill.classList.toggle("status-ok", ok);
        depthPill.classList.toggle("status-bad", known && !ok);
        const age = conn.depth_frame_age_sec;
        depthPill.title = age == null
            ? "Waiting for depth frame"
            : `Last depth frame ${age}s ago`;
    }
}

function getDestination(object, command) {
    if (!object || !command) return null;
    if (object.category === "tool") return command.destinations.tool;
    const criteria = command.primary_criteria;
    if (!criteria) return null;
    return command.destinations[object[criteria]] || null;
}

function getCurrentObject() {
    // 5-enum: target_locked → state=moving + target. 모션 중 robot.target 우선.
    if (isSortFlowState(appState.robot.state) && appState.robot.target) {
        return appState.robot.target;
    }
    return appState.vision.objects.find(object => object.id === appState.robot.current_target_id);
}

function getProgressPercent() {
    const current = appState.robot.task_progress.current;
    const total = appState.robot.task_progress.total;
    return total ? Math.round((current / total) * 100) : 0;
}

function summarizeRemainingObjects() {
    if (remainingSnapshot) return { ...remainingSnapshot.remaining };
    return summarizeObjects(appState.vision.objects);
}

function summarizeObjects(objects) {
    return (objects || []).reduce((summary, object) => {
        const category = object.category || "unknown";
        if (summary[category] == null) summary[category] = 0;
        summary[category] += 1;
        summary.total += 1;
        return summary;
    }, { bolt: 0, nut: 0, tool: 0, total: 0 });
}

function isSortFlowState(state) {
    // 5-enum: motion 중인 state면 sort/pick 진행으로 간주.
    return ["moving", "picking", "placing"].includes(state);
}

function makeRemainingSnapshot(state) {
    const targetObjects = state.command.targets?.length
        ? state.vision.objects.filter((object) => state.command.targets.includes(object.category))
        : state.vision.objects;
    const serverSummary = state.robot.target_pose_preview?.remaining_summary;
    return {
        commandId: state.command.command_id,
        total: state.robot.task_progress.total || targetObjects.length,
        remaining: serverSummary ? { bolt: 0, nut: 0, tool: 0, total: 0, ...serverSummary } : summarizeObjects(targetObjects),
        completedIds: new Set(),
    };
}

function syncRemainingSnapshot(state) {
    const robot = state.robot;
    const commandId = state.command.command_id;

    if (!isSortFlowState(robot.state)) {
        return;
    }

    if (!remainingSnapshot || remainingSnapshot.commandId !== commandId) {
        remainingSnapshot = makeRemainingSnapshot(state);
    }

    // Prefer authoritative server-provided summary when available — robot_motion_node
    // emits remaining_summary on every status (in-flight + done). Falls back to
    // local decrement if server didn't include it.
    // 5-enum: 항목 완료 시점은 state="moving" + phase="item_done" (별도 sort_item_done 없음).
    const itemDone = robot.state === "moving" && robot.phase === "item_done";
    const serverSummary = robot.target_pose_preview?.remaining_summary;
    if (serverSummary) {
        remainingSnapshot.remaining = { bolt: 0, nut: 0, tool: 0, total: 0, ...serverSummary };
        if (robot.current_target_id && itemDone) {
            remainingSnapshot.completedIds.add(robot.current_target_id);
        }
        return;
    }

    const target = robot.target || state.vision.objects.find((object) => object.id === robot.current_target_id);
    const shouldDecrement =
        target &&
        robot.current_target_id &&
        itemDone &&
        !remainingSnapshot.completedIds.has(robot.current_target_id);

    if (shouldDecrement) {
        const category = target.category || "unknown";
        if (remainingSnapshot.remaining[category] == null) remainingSnapshot.remaining[category] = 0;
        remainingSnapshot.remaining[category] = Math.max(0, remainingSnapshot.remaining[category] - 1);
        remainingSnapshot.remaining.total = Math.max(0, remainingSnapshot.remaining.total - 1);
        remainingSnapshot.completedIds.add(robot.current_target_id);
    }
}

function formatObjectLabel(object) {
    if (!object) return "None";
    if (object.name) return object.name;
    return `${object.color || "-"} ${object.shape || "-"} ${object.category}`.trim();
}

function formatCoordinates(coordinates) {
    if (!coordinates) return "-";
    return `x ${coordinates.x}, y ${coordinates.y}, z ${coordinates.z}`;
}

function formatPixel(pixel) {
    if (!pixel) return "-";
    return `x ${pixel.x}, y ${pixel.y}`;
}

function formatDepth(depthMm) {
    return Number.isFinite(Number(depthMm)) ? `${Number(depthMm).toFixed(1)} mm` : "-";
}

function formatOptionalError(error) {
    return error ? String(error) : "-";
}

function formatConfidence(confidence) {
    return Number.isFinite(Number(confidence)) ? Number(confidence).toFixed(2) : "-";
}

function escapeHtml(value) {
    return String(value ?? "")
        .replace(/&/g, "&amp;")
        .replace(/</g, "&lt;")
        .replace(/>/g, "&gt;")
        .replace(/"/g, "&quot;")
        .replace(/'/g, "&#039;");
}

function renderDetectionMap() {
    const currentId = appState.robot.current_target_id;
    const robotState = appState.robot.state;
    const isSortActive = isSortInProgressState(robotState);
    const imageWidth = appState.vision.image_width || 640;
    const imageHeight = appState.vision.image_height || 480;

    // STOP 직후 YOLO가 0 objects 반환할 때 (sim camera 각도 변화, 일시 detection 실패 등)
    // 직전 non-empty detection을 fallback으로 표시 — bbox 갑자기 사라지는 회귀 방지.
    let visionObjects = appState.vision.objects;
    if (visionObjects.length > 0) {
        lastNonEmptyVisionObjects = visionObjects;
    } else if (!isSortActive && lastNonEmptyVisionObjects.length > 0) {
        visionObjects = lastNonEmptyVisionObjects;
    }

    function classify(object) {
        const classes = [];
        if (isSortActive) classes.push("frozen");
        if (object.id === currentId) classes.push("current");
        if (sortCompletedIds.has(object.id)) classes.push("processed");
        return classes.join(" ");
    }

    const bboxOverlays = visionObjects.filter((object) => object.bbox).map((object) => {
        const { x, y, width, height, points, angle_deg } = object.bbox;
        const destination = getDestination(object, appState.command) || "-";
        const extraClass = classify(object);
        const checkmark = sortCompletedIds.has(object.id) ? "✓ " : "";
        const angleSuffix = (Number.isFinite(angle_deg) && Number.isFinite(object.grasp_yaw_offset_deg))
            ? ` ${Math.round(angle_deg)}°`
            : "";
        const label = `${checkmark}${object.name || formatObjectLabel(object)}${angleSuffix} ${formatConfidence(object.confidence)} -> ${destination}`;
        const labelX = x;
        const labelY = Math.max(16, y - 8);
        if (Array.isArray(points) && points.length >= 3) {
            const pointsAttr = points.map((p) => `${p.x},${p.y}`).join(" ");
            return `
                <g class="camera-bbox ${extraClass}">
                    <polygon points="${pointsAttr}" />
                    <text x="${labelX}" y="${labelY}">${escapeHtml(label)}</text>
                </g>
            `;
        }
        return `
            <g class="camera-bbox ${extraClass}">
                <rect x="${x}" y="${y}" width="${width}" height="${height}" rx="0" />
                <text x="${labelX}" y="${labelY}">${escapeHtml(label)}</text>
            </g>
        `;
    }).join("");
    const objectMarkers = visionObjects.filter((object) => !object.bbox).map((object) => {
        const left = Math.max(8, Math.min(92, (object.coordinates.x / 500) * 100));
        const top = Math.max(10, Math.min(90, (object.coordinates.y / 420) * 100));
        const destination = getDestination(object, appState.command) || "-";
        const extraClass = classify(object);
        const checkmark = sortCompletedIds.has(object.id) ? "✓ " : "";
        return `
            <div class="camera-object ${extraClass}" style="left:${left}%; top:${top}%;">
                <strong>${checkmark}${object.id}</strong>
                ${formatObjectLabel(object)}<br>
                target ${destination}
            </div>
        `;
    }).join("");
    const detectionMap = document.getElementById("detectionMap");
    if (!detectionMap.querySelector(".camera-stream")) {
        detectionMap.innerHTML =
            `<img class="camera-stream" src="/api/camera/color.mjpg" alt="RealSense color stream with YOLO detections">
             <div class="camera-grid"></div>
             <div class="camera-crosshair"></div>
             <svg class="camera-bbox-layer" preserveAspectRatio="xMidYMid meet" aria-hidden="true"></svg>
             <div class="camera-marker-layer"></div>
             <div class="camera-empty-overlay" hidden>Waiting for vision...</div>
             <div class="snapshot-overlay" hidden></div>`;
    }

    const bboxLayer = detectionMap.querySelector(".camera-bbox-layer");
    const markerLayer = detectionMap.querySelector(".camera-marker-layer");
    const emptyOverlay = detectionMap.querySelector(".camera-empty-overlay");
    const snapshotOverlay = detectionMap.querySelector(".snapshot-overlay");
    bboxLayer.setAttribute("viewBox", `0 0 ${imageWidth} ${imageHeight}`);
    // 모션 중엔 bbox/marker 렌더 skip — server YOLO paused지만 appState.vision 캐시 잔존.
    // 단 motion 진입 직후 5초 grace — 직전 detection이 자연스럽게 fade out.
    // home/관측 상태에선 항상 표시. (사용자 요청: "움직이면서 bbox 떠있으니까 정신없음, 5초간 유지")
    const observing = robotState === "moving" && appState.robot.phase === "observing";
    const inGrace = isSortActive && motionStartedAt > 0 && (Date.now() - motionStartedAt) < BBOX_GRACE_MS;
    const renderBboxes = !isSortActive || observing || inGrace;
    bboxLayer.innerHTML = renderBboxes ? bboxOverlays : "";
    markerLayer.innerHTML = renderBboxes ? objectMarkers : "";
    if (emptyOverlay) emptyOverlay.hidden = visionObjects.length > 0;
    if (snapshotOverlay) {
        if (isSortActive) {
            const total = (appState.robot.task_progress && appState.robot.task_progress.total) || 0;
            const current = (appState.robot.task_progress && appState.robot.task_progress.current) || 0;
            snapshotOverlay.textContent = total > 0
                ? `📸 Snapshot frozen — Sorting ${current}/${total}`
                : "📸 Snapshot frozen — Sort in progress";
            snapshotOverlay.hidden = false;
        } else {
            snapshotOverlay.hidden = true;
        }
    }
}

function renderObjectQueue() {
    document.getElementById("objectQueue").innerHTML = appState.vision.objects.map((object) => {
        const destination = getDestination(object, appState.command) || "-";
        const currentClass = object.id === appState.robot.current_target_id ? " class=\"current-row\"" : "";
        return `
            <tr${currentClass}>
                <td>${object.id}</td>
                <td>${object.category}</td>
                <td>${object.color || "-"}</td>
                <td>${object.shape || "-"}</td>
                <td>${formatConfidence(object.confidence)}</td>
                <td>${destination}</td>
                <td>${formatCoordinates(object.coordinates)}</td>
            </tr>
        `;
    }).join("");
}

function renderAdminHud() {
    const currentObject = getCurrentObject();
    const destination = getDestination(currentObject, appState.command);
    const progressPercent = getProgressPercent();
    const remaining = summarizeRemainingObjects();
    const state = appState.robot.state;
    const stateColors = {
        idle: "#8affb6",
        target_preview: "#66a3ff",
        target_locked: "#00ffff",
        waiting_target: "#ffcc66",
        moving: "#00ffff",
        moving_approach: "#00ffff",
        approach_reached: "#8affb6",
        picking: "#ffcc66",
        picked: "#8affb6",
        placing: "#66a3ff",
        error: "#ff4d4d"
    };
    const stateColor = stateColors[state] || "#ffffff";

    document.getElementById("hudState").textContent = state;
    document.getElementById("hudAction").textContent = appState.command.action;
    document.getElementById("hudProgressText").textContent =
        `${appState.robot.task_progress.current}/${appState.robot.task_progress.total} (${progressPercent}%)`;
    document.getElementById("progressFill").style.width = `${progressPercent}%`;
    document.getElementById("stateDot").style.background = stateColor;
    document.getElementById("stateDot").style.boxShadow = `0 0 16px ${stateColor}`;
    document.getElementById("visionTimestamp").textContent = `Vision timestamp: ${appState.vision.timestamp}`;
    syncVoiceStatus();
    updateConnectionPills(appState.connection);

    if (currentObject) {
        const preview = appState.robot.target_pose_preview;
        document.getElementById("currentObjectTitle").textContent = formatObjectLabel(currentObject);
        document.getElementById("currentObjectDetails").innerHTML = `
            <dt>ID</dt><dd>${currentObject.id}</dd>
            <dt>Category</dt><dd>${currentObject.category}</dd>
            <dt>Color</dt><dd>${currentObject.color || "-"}</dd>
            <dt>Shape</dt><dd>${currentObject.shape || "-"}</dd>
            <dt>Destination</dt><dd>${destination || "unassigned"}</dd>
            <dt>Coordinate</dt><dd>${formatCoordinates(currentObject.coordinates)}</dd>
            <dt>Coord Unit</dt><dd>${currentObject.coordinate_unit || "-"}</dd>
            <dt>Coord Frame</dt><dd>${currentObject.coordinate_frame || "-"}</dd>
            ${preview ? `
                <dt>Preview</dt><dd>${preview.source || "camera"}</dd>
                <dt>Camera XYZ</dt><dd>${formatCoordinates(preview.camera_coordinates)}</dd>
                <dt>Camera Unit</dt><dd>${preview.camera_unit || "-"}</dd>
                <dt>Pixel</dt><dd>${formatPixel(preview.pixel)}</dd>
                <dt>Depth</dt><dd>${formatDepth(preview.depth_mm)}</dd>
                <dt>Robot Base XYZ</dt><dd>${formatCoordinates(preview.robot_base_coordinates)}</dd>
                <dt>Approach Pose</dt><dd>${Array.isArray(preview.approach_pose) ? preview.approach_pose.map((value) => Number(value).toFixed(2)).join(", ") : "-"}</dd>
                <dt>Pick Pose</dt><dd>${Array.isArray(preview.pick_pose) ? preview.pick_pose.map((value) => Number(value).toFixed(2)).join(", ") : "-"}</dd>
                ${preview.robot_base_error ? `<dt>Base Error</dt><dd>${escapeHtml(formatOptionalError(preview.robot_base_error))}</dd>` : ""}
            ` : ""}
        `;
    } else {
        document.getElementById("currentObjectTitle").textContent = "None";
        document.getElementById("currentObjectDetails").innerHTML = `
            <dt>Status</dt><dd>Waiting for target object</dd>
        `;
    }

    document.getElementById("remainingList").innerHTML = [
        ["Bolt", remaining.bolt],
        ["Nut", remaining.nut],
        ["Tool", remaining.tool],
        ["Total", remaining.total]
    ].map(([label, value]) => `<div class="summary-card"><span>${label}</span><strong>${value}</strong></div>`).join("");

    document.getElementById("robotMessage").textContent = appState.robot.message;
    document.getElementById("commandText").textContent = appState.command.raw_text;
    renderDetectionMap();
    renderObjectQueue();
}

function enterAdminMode() {
    adminMode = true;
    renderAdminHud();
    document.body.classList.add("admin-mode");
    document.getElementById("adminHud").classList.add("visible");
    document.getElementById("adminHud").setAttribute("aria-hidden", "false");
    particleSystem.visible = performance.now() < wakePulseUntil;
}

function exitAdminMode() {
    adminMode = false;
    document.body.classList.remove("admin-mode");
    document.body.classList.remove("ui-open");
    document.getElementById("adminHud").classList.remove("visible");
    document.getElementById("adminHud").setAttribute("aria-hidden", "true");
    particleSystem.visible = true;
    updateColor(document.getElementById("colorInput").value);
    setTemplate("fireworks");
}

function toggleAdminMode() {
    if (adminMode) {
        exitAdminMode();
    } else {
        enterAdminMode();
    }
}

function toggleUiPanel() {
    document.body.classList.toggle("ui-open");
}

function getPalmCenter(landmarks) {
    const palmIndices = [0, 5, 9, 13, 17];
    return palmIndices.reduce((center, index) => {
        center.x += landmarks[index].x / palmIndices.length;
        center.y += landmarks[index].y / palmIndices.length;
        center.z += landmarks[index].z / palmIndices.length;
        return center;
    }, { x: 0, y: 0, z: 0 });
}

function getCenterDistance(a, b) {
    if (!a || !b) return Number.POSITIVE_INFINITY;
    return Math.sqrt(
        Math.pow(a.x - b.x, 2) +
        Math.pow(a.y - b.y, 2) +
        Math.pow((a.z || 0) - (b.z || 0), 2)
    );
}

function chooseInitialHand(hands) {
    if (!hands.length) return null;
    let bestHand = null;
    let bestScore = Number.POSITIVE_INFINITY;

    hands.forEach((landmarks, index) => {
        const center = getPalmCenter(landmarks);
        const screenCenterDistance = Math.sqrt(Math.pow(center.x - 0.5, 2) + Math.pow(center.y - 0.5, 2));
        if (screenCenterDistance < bestScore) {
            bestScore = screenCenterDistance;
            bestHand = { index, landmarks, center };
        }
    });

    return bestHand;
}

function getActiveHandSelection(hands) {
    const now = performance.now();

    if (!hands.length) {
        if (activeHand && now - activeHand.lastSeenAt <= ACTIVE_HAND_TIMEOUT_MS) {
            activeHandStatus = `lost ${Math.ceil((ACTIVE_HAND_TIMEOUT_MS - (now - activeHand.lastSeenAt)) / 1000)}s`;
            return null;
        }

        activeHand = null;
        activeHandStatus = "searching";
        return null;
    }

    if (!activeHand) {
        const selected = chooseInitialHand(hands);
        if (!selected) return null;
        activeHand = {
            center: selected.center,
            lastSeenAt: now,
            lockedAt: now
        };
        activeHandStatus = `locked hand ${selected.index + 1}`;
        return selected;
    }

    let nearest = null;
    let nearestDistance = Number.POSITIVE_INFINITY;

    hands.forEach((landmarks, index) => {
        const center = getPalmCenter(landmarks);
        const distance = getCenterDistance(center, activeHand.center);
        if (distance < nearestDistance) {
            nearestDistance = distance;
            nearest = { index, landmarks, center };
        }
    });

    if (nearest && nearestDistance <= ACTIVE_HAND_MATCH_THRESHOLD) {
        activeHand.center = nearest.center;
        activeHand.lastSeenAt = now;
        activeHandStatus = `locked hand ${nearest.index + 1}`;
        return nearest;
    }

    if (now - activeHand.lastSeenAt <= ACTIVE_HAND_TIMEOUT_MS) {
        activeHandStatus = `locked, waiting ${Math.ceil((ACTIVE_HAND_TIMEOUT_MS - (now - activeHand.lastSeenAt)) / 1000)}s`;
        return null;
    }

    activeHand = null;
    activeHandStatus = "searching";
    return getActiveHandSelection(hands);
}

function updateActiveHandStatus() {
    const statusElement = document.getElementById("activeHandStatus");
    if (statusElement) statusElement.textContent = activeHandStatus;
}

function resetDwellClick(options = {}) {
    const { hideCursor = true, resetZone = true } = options;
    hoverTarget = null;
    hoverStartedAt = 0;
    if (resetZone) resetHoverZone();
    const cursor = document.getElementById("handCursor");
    if (cursor) {
        cursor.classList.remove("dwelling");
        if (hideCursor) cursor.classList.remove("visible");
        cursor.style.setProperty("--dwell-progress", "0%");
    }
    if (hideCursor) document.body.classList.remove("hand-ui-hover");
}

function updateHandCursor(indexTip) {
    const cursor = document.getElementById("handCursor");
    if (!cursor) return;

    const { x, y } = getHandCursorPoint(indexTip);
    cursor.style.left = `${x}px`;
    cursor.style.top = `${y}px`;
    cursor.classList.add("visible");
    updateHandUiHover(x, y);
}

function getHandCursorPoint(indexTip) {
    return {
        x: (1 - indexTip.x) * window.innerWidth,
        y: indexTip.y * window.innerHeight
    };
}

function updateHandUiHover(x, y) {
    const ui = document.getElementById("ui");
    document.body.classList.toggle("hand-ui-hover", adminMode && isPointInsideElement(x, y, ui));
}

function setHoverZoneProgress(progress) {
    const hoverZone = document.getElementById("hoverZone");
    const progressBar = document.getElementById("hoverZoneProgress");
    const state = document.getElementById("hoverZoneState");
    const adminPill = document.getElementById("adminHoverPill");
    const adminState = document.getElementById("adminHoverState");
    const normalized = Math.max(0, Math.min(100, progress));

    if (hoverZone) hoverZone.classList.toggle("arming", normalized > 0 && normalized < 100);
    if (adminPill) {
        adminPill.classList.toggle("arming", normalized > 0 && normalized < 100);
        adminPill.style.setProperty("--hover-progress", `${normalized}%`);
    }
    if (progressBar) progressBar.style.width = `${normalized}%`;
    if (state && normalized === 0) state.textContent = hoverModeActive ? "Active" : "Standby";
    if (adminState && normalized === 0) adminState.textContent = hoverModeActive ? "Active" : "Standby";
}

function showHoverModeNotice(message) {
    const notice = document.getElementById("hoverModeNotice");
    if (!notice) return;

    notice.textContent = message;
    notice.classList.add("visible");
    if (hoverNoticeTimer) window.clearTimeout(hoverNoticeTimer);
    hoverNoticeTimer = window.setTimeout(() => {
        notice.classList.remove("visible");
        hoverNoticeTimer = null;
    }, 1600);
}

function setHoverMode(active) {
    hoverModeActive = active;
    hoverModeActivatedAt = active ? performance.now() : 0;
    document.body.classList.toggle("hover-mode", hoverModeActive);
    updateColor(getCurrentModeColor());
    setHoverZoneProgress(0);
    showHoverModeNotice(hoverModeActive ? "Hover Mode Activated" : "Hover Mode Deactivated");
}

function resetHoverZone() {
    hoverZoneArmedAt = 0;
    hoverZoneNeedsExit = false;
    setHoverZoneProgress(0);
}

function updateHoverZone(indexTip) {
    const hoverZone = document.getElementById("hoverZone");
    const adminPill = document.getElementById("adminHoverPill");
    if (!hoverZone && !adminPill) return;

    const { x, y } = getHandCursorPoint(indexTip);
    const zoneElement = adminMode && adminPill ? adminPill : hoverZone;
    const inZone = isPointInsideElement(x, y, zoneElement);
    const now = performance.now();

    if (!inZone) {
        hoverZoneNeedsExit = false;
        resetHoverZone();
        return;
    }

    if (hoverZoneNeedsExit) {
        setHoverZoneProgress(0);
        return;
    }

    if (!hoverZoneArmedAt || now - lastHoverZoneToggleAt < HOVER_ZONE_COOLDOWN_MS) {
        hoverZoneArmedAt = now;
    }

    const elapsed = now - hoverZoneArmedAt;
    const progress = Math.min(100, (elapsed / HOVER_ZONE_DWELL_MS) * 100);
    setHoverZoneProgress(progress);

    const state = document.getElementById("hoverZoneState");
    if (state) state.textContent = hoverModeActive ? "Hold to deactivate" : "Hold to activate";
    const adminState = document.getElementById("adminHoverState");
    if (adminState) adminState.textContent = hoverModeActive ? "Deactivate" : "Activate";

    if (elapsed >= HOVER_ZONE_DWELL_MS && now - lastHoverZoneToggleAt >= HOVER_ZONE_COOLDOWN_MS) {
        lastHoverZoneToggleAt = now;
        hoverZoneArmedAt = now;
        hoverZoneNeedsExit = true;
        setHoverMode(!hoverModeActive);
    }
}

function isPointInsideElement(x, y, element) {
    if (!element) return false;
    const rect = element.getBoundingClientRect();
    return x >= rect.left && x <= rect.right && y >= rect.top && y <= rect.bottom;
}

function isHandOverControlSurface(indexTip) {
    const { x, y } = getHandCursorPoint(indexTip);
    const cursor = document.getElementById("handCursor");
    const previousVisibility = cursor ? cursor.style.visibility : "";
    if (cursor) cursor.style.visibility = "hidden";
    const element = document.elementFromPoint(x, y);
    if (cursor) cursor.style.visibility = previousVisibility;

    return Boolean(
        element?.closest("#ui, button, [data-dwell-click]") ||
        isPointInsideElement(x, y, document.getElementById("hoverZone"))
    );
}

function getDwellTarget(x, y) {
    const cursor = document.getElementById("handCursor");
    const previousVisibility = cursor ? cursor.style.visibility : "";
    if (cursor) cursor.style.visibility = "hidden";
    const element = document.elementFromPoint(x, y);
    if (cursor) cursor.style.visibility = previousVisibility;
    return element?.closest("button, [data-dwell-click]");
}

function updateDwellClick(indexTip) {
    const cursor = document.getElementById("handCursor");
    const { x, y } = getHandCursorPoint(indexTip);
    const target = getDwellTarget(x, y);
    const now = performance.now();

    if (!target || target.disabled) {
        hoverTarget = null;
        hoverStartedAt = 0;
        if (cursor) {
            cursor.classList.remove("dwelling");
            cursor.style.setProperty("--dwell-progress", "0%");
        }
        return;
    }

    if (hoverTarget !== target) {
        hoverTarget = target;
        hoverStartedAt = now;
    }

    const elapsed = now - hoverStartedAt;
    const progress = Math.min(100, (elapsed / DWELL_CLICK_MS) * 100);
    if (cursor) {
        cursor.classList.add("dwelling");
        cursor.style.setProperty("--dwell-progress", `${progress}%`);
    }

    if (elapsed >= DWELL_CLICK_MS && now - lastDwellClickAt >= DWELL_COOLDOWN_MS) {
        lastDwellClickAt = now;
        hoverStartedAt = now;
        target.click();
        if (cursor) cursor.style.setProperty("--dwell-progress", "0%");
    }
}

function openDebugWindow() {
    if (debugWindow && !debugWindow.closed) {
        debugWindow.focus();
        startHandTracking();
        return;
    }

    debugWindow = window.open('', 'mediapipe-hand-debug', 'width=760,height=620');
    if (!debugWindow) {
        document.getElementById('status').innerText = 'Popup blocked. Allow popups, then click Hand Debug again.';
        return;
    }

    debugWindow.document.write(`
        <!DOCTYPE html>
        <html>
        <head>
            <title>MediaPipe Hand Debug</title>
            <style>
                * { box-sizing: border-box; }
                body {
                    margin: 0;
                    background: #101014;
                    color: white;
                    font-family: 'Segoe UI', sans-serif;
                    display: grid;
                    grid-template-rows: auto 1fr;
                    min-height: 100vh;
                }
                header {
                    padding: 14px 18px;
                    background: rgba(255,255,255,0.08);
                    border-bottom: 1px solid rgba(255,255,255,0.14);
                    display: flex;
                    justify-content: space-between;
                    align-items: center;
                    gap: 16px;
                }
                h1 { margin: 0; font-size: 16px; font-weight: 500; }
                #debugMeta { color: rgba(255,255,255,0.65); font-size: 13px; }
                main {
                    display: grid;
                    place-items: center;
                    padding: 18px;
                }
                canvas {
                    width: min(100%, 720px);
                    aspect-ratio: 4 / 3;
                    background: #050505;
                    border: 1px solid rgba(255,255,255,0.16);
                    border-radius: 8px;
                }
            </style>
        </head>
        <body>
            <header>
                <h1>MediaPipe Hand Debug</h1>
                <div id="debugMeta">Waiting for camera...</div>
            </header>
            <main>
                <canvas id="handDebugCanvas" width="640" height="480"></canvas>
            </main>
        </body>
        </html>
    `);
    debugWindow.document.close();
    debugCanvas = debugWindow.document.getElementById('handDebugCanvas');
    debugCtx = debugCanvas.getContext('2d');
    startDebugVideoLoop();
    startHandTracking();
}

function drawDebugResults(results, activeSelection) {
    lastHandDebugResults = { results, activeSelection };
    if (!debugWindow || debugWindow.closed || !debugCtx) return;

    const width = debugCanvas.width;
    const height = debugCanvas.height;
    debugCtx.clearRect(0, 0, width, height);

    if (results.image) {
        debugCtx.save();
        debugCtx.translate(width, 0);
        debugCtx.scale(-1, 1);
        debugCtx.drawImage(results.image, 0, 0, width, height);
        debugCtx.restore();
    }

    const hands = results.multiHandLandmarks || [];
    const meta = debugWindow.document.getElementById('debugMeta');
    meta.textContent = hands.length
        ? `Hands detected: ${hands.length} | Active: ${activeHandStatus}`
        : `No hands detected | Active: ${activeHandStatus}`;

    hands.forEach((landmarks, handIndex) => {
        const isActive = activeSelection && handIndex === activeSelection.index;
        const hue = isActive ? '#ffcc66' : 'rgba(255,255,255,0.32)';
        debugCtx.lineWidth = isActive ? 4 : 2;
        debugCtx.strokeStyle = hue;
        debugCtx.fillStyle = hue;

        const connections = window.HAND_CONNECTIONS || handConnectionsFallback;
        connections.forEach(([start, end]) => {
            const a = landmarks[start];
            const b = landmarks[end];
            debugCtx.beginPath();
            debugCtx.moveTo((1 - a.x) * width, a.y * height);
            debugCtx.lineTo((1 - b.x) * width, b.y * height);
            debugCtx.stroke();
        });

        landmarks.forEach((point, index) => {
            const x = (1 - point.x) * width;
            const y = point.y * height;
            debugCtx.beginPath();
            debugCtx.arc(x, y, index === 0 ? 6 : 4, 0, Math.PI * 2);
            debugCtx.fill();
        });

        const palmCenter = getPalmCenter(landmarks);
        debugCtx.beginPath();
        debugCtx.fillStyle = isActive ? '#ffcc66' : 'rgba(255,255,255,0.5)';
        debugCtx.arc((1 - palmCenter.x) * width, palmCenter.y * height, isActive ? 12 : 8, 0, Math.PI * 2);
        debugCtx.fill();

        if (isActive) {
            const labelX = (1 - palmCenter.x) * width + 14;
            const labelY = palmCenter.y * height - 14;
            debugCtx.font = '700 14px Segoe UI, sans-serif';
            debugCtx.fillStyle = '#ffcc66';
            debugCtx.fillText('ACTIVE HAND', labelX, labelY);
        }
    });
}

function updateDebugMeta(message) {
    if (!debugWindow || debugWindow.closed) return;
    const meta = debugWindow.document.getElementById('debugMeta');
    if (meta) meta.textContent = message;
}

function drawDebugVideoFrame() {
    if (!debugWindow || debugWindow.closed || !debugCtx || !debugCanvas) {
        debugAnimationFrame = null;
        return;
    }

    if (lastHandDebugResults) {
        debugAnimationFrame = debugWindow.requestAnimationFrame(drawDebugVideoFrame);
        return;
    }

    const width = debugCanvas.width;
    const height = debugCanvas.height;
    debugCtx.clearRect(0, 0, width, height);

    if (video.readyState >= HTMLMediaElement.HAVE_CURRENT_DATA) {
        debugCtx.save();
        debugCtx.translate(width, 0);
        debugCtx.scale(-1, 1);
        debugCtx.drawImage(video, 0, 0, width, height);
        debugCtx.restore();
        updateDebugMeta(handTrackingStarted ? 'Camera active. Waiting for hand model...' : 'Camera preview active. Starting hand model...');
    } else {
        updateDebugMeta(handTrackingStarting ? 'Requesting camera permission...' : 'Waiting for camera...');
    }

    debugAnimationFrame = debugWindow.requestAnimationFrame(drawDebugVideoFrame);
}

function startDebugVideoLoop() {
    lastHandDebugResults = null;
    if (debugAnimationFrame || !debugWindow || debugWindow.closed) return;
    debugAnimationFrame = debugWindow.requestAnimationFrame(drawDebugVideoFrame);
}

// --- Hand Tracking (MediaPipe) ---
const video = document.createElement('video');
video.autoplay = true;
video.muted = true;
video.playsInline = true;

const hands = new Hands({
    locateFile: (file) => `https://cdn.jsdelivr.net/npm/@mediapipe/hands/${file}`
});

hands.setOptions({
    maxNumHands: 2,
    modelComplexity: 1,
    minDetectionConfidence: 0.5,
    minTrackingConfidence: 0.5
});

hands.onResults((results) => {
    const detectedHands = results.multiHandLandmarks || [];
    const activeSelection = getActiveHandSelection(detectedHands);
    updateActiveHandStatus();
    drawDebugResults(results, activeSelection);

    if (activeSelection) {
        document.getElementById('status').innerText = `Active hand detected: ${activeHandStatus}`;

        const landmarks = activeSelection.landmarks;
        const indexTip = landmarks[8];
        updateHandCursor(indexTip);
        updateHoverZone(indexTip);

        if (!hoverModeActive) {
            document.getElementById('status').innerText = `Hand detected. Hover mode is standby. ${activeHandStatus}`;
            resetDwellClick({ hideCursor: false, resetZone: false });
            return;
        }

        updateDwellClick(indexTip);
        document.getElementById('status').innerText = isHandOverControlSurface(indexTip)
            ? `Hover mode active. UI control locked. ${activeHandStatus}`
            : `Hover mode active. Dwell click ready. ${activeHandStatus}`;
    } else {
        document.getElementById('status').innerText = `No active hand input. ${activeHandStatus}`;
        resetDwellClick();
    }
});

function startHandTracking() {
    if (handTrackingStarted || handTrackingStarting) return;
    if (typeof Camera === "undefined") {
        document.getElementById('status').innerText = "MediaPipe camera library is not loaded.";
        updateDebugMeta("MediaPipe camera library is not loaded.");
        return;
    }

    handTrackingStarting = true;
    document.getElementById('status').innerText = "Starting hand tracking camera...";
    updateDebugMeta("Requesting camera permission...");

    cameraUtils = new Camera(video, {
        onFrame: async () => { await hands.send({image: video}); },
        width: 640,
        height: 480
    });

    Promise.resolve(cameraUtils.start())
        .then(() => {
            handTrackingStarted = true;
            handTrackingStarting = false;
            document.getElementById('status').innerText = "Hand tracking camera started.";
            updateDebugMeta("Camera active. Waiting for hands...");
        })
        .catch((error) => {
            handTrackingStarted = false;
            handTrackingStarting = false;
            cameraUtils = null;
            const message = error?.message || String(error);
            document.getElementById('status').innerText = `Hand camera failed: ${message}`;
            updateDebugMeta(`Camera failed: ${message}`);
        });
}

if (AUTO_HAND_TRACKING) {
    startHandTracking();
}

pollStatusOnce();
window.setInterval(pollStatusOnce, STATUS_POLL_INTERVAL_MS);

// --- Animation Loop ---
setTemplate('fireworks');
updateColor(BASE_PARTICLE_COLOR);
setHoverZoneProgress(0);
initGridSplitters();

if (AUTO_ADMIN_MODE) {
    window.setTimeout(() => {
        if (!adminMode) enterAdminMode();
    }, ADMIN_AUTO_DELAY_MS);
}

// --- Admin HUD grid splitters ---
// 사용자가 패널 사이를 드래그해 main grid의 col1(camera) 너비, row1 높이,
// footer의 col1(robot message) 너비를 조정. 변경 즉시 localStorage
// 'grid-sizes-v1'에 저장 — 새로고침/admin 재진입 후에도 유지.
function initGridSplitters() {
    const STORAGE_KEY = 'grid-sizes-v1';

    let saved = {};
    try { saved = JSON.parse(localStorage.getItem(STORAGE_KEY) || '{}'); } catch (e) {}

    function persistAll() {
        try { localStorage.setItem(STORAGE_KEY, JSON.stringify(saved)); } catch (e) {}
    }

    function getGap(el) {
        return parseFloat(getComputedStyle(el).getPropertyValue('gap')) || 16;
    }

    function getTrackPx(el, prop) {
        return getComputedStyle(el).getPropertyValue(prop).trim().split(/\s+/).map(parseFloat);
    }

    // 공통 splitter 빌더 — container 안에 divider 삽입 + drag 핸들러 + 위치 업데이트.
    function makeSplitter(opts) {
        const { container, axis, varName, savedKey, minBefore, minAfter, position } = opts;
        if (!container) return;
        if (saved[savedKey]) container.style.setProperty(varName, saved[savedKey]);

        const divider = document.createElement('div');
        divider.className = `grid-divider grid-divider-${axis === 'x' ? 'v' : 'h'}`;
        divider.title = '드래그해서 비율 조정';
        container.appendChild(divider);

        function refresh() {
            const cols = getTrackPx(container, 'grid-template-columns');
            const rows = getTrackPx(container, 'grid-template-rows');
            const gap = getGap(container);
            position(divider, cols, rows, gap);
        }

        divider.addEventListener('mousedown', (e) => {
            e.preventDefault();
            divider.classList.add('dragging');
            const rect = container.getBoundingClientRect();
            const startX = e.clientX;
            const startY = e.clientY;
            const cols = getTrackPx(container, 'grid-template-columns');
            const rows = getTrackPx(container, 'grid-template-rows');
            const startSize = axis === 'x' ? cols[0] : rows[0];
            const total = axis === 'x' ? rect.width : rect.height;

            function onMove(ev) {
                const delta = axis === 'x' ? ev.clientX - startX : ev.clientY - startY;
                const next = Math.max(minBefore, Math.min(total - minAfter, startSize + delta));
                container.style.setProperty(varName, next + 'px');
                refresh();
            }
            function onUp() {
                divider.classList.remove('dragging');
                document.removeEventListener('mousemove', onMove);
                document.removeEventListener('mouseup', onUp);
                saved[savedKey] = container.style.getPropertyValue(varName);
                persistAll();
            }
            document.addEventListener('mousemove', onMove);
            document.addEventListener('mouseup', onUp);
        });

        refresh();
        window.addEventListener('resize', refresh);
        if (typeof ResizeObserver !== 'undefined') {
            new ResizeObserver(refresh).observe(container);
        }
    }

    const main = document.querySelector('.dashboard-main');
    if (main) {
        // 수직: col1(camera) ↔ col2-3(target/remaining/queue)
        makeSplitter({
            container: main,
            axis: 'x',
            varName: '--col1-width',
            savedKey: 'col1Width',
            minBefore: 240,
            minAfter: 400,
            position: (d, cols, rows, gap) => {
                d.style.left = (cols[0] + gap / 2 - 4) + 'px';
            },
        });
        // 수평: row1 ↔ row2 (queue). camera 영역(col1) 제외.
        makeSplitter({
            container: main,
            axis: 'y',
            varName: '--row1-height',
            savedKey: 'row1Height',
            minBefore: 180,
            minAfter: 136,
            position: (d, cols, rows, gap) => {
                d.style.top = (rows[0] + gap / 2 - 4) + 'px';
                d.style.left = (cols[0] + gap) + 'px';
                d.style.right = '0px';
            },
        });
    }

    const footer = document.querySelector('.dashboard-footer');
    if (footer) {
        // 수직: Robot Message ↔ Operator Command
        makeSplitter({
            container: footer,
            axis: 'x',
            varName: '--footer-col1',
            savedKey: 'footerCol1',
            minBefore: 200,
            minAfter: 200,
            position: (d, cols, rows, gap) => {
                d.style.left = (cols[0] + gap / 2 - 4) + 'px';
            },
        });
    }
}

function animate() {
    requestAnimationFrame(animate);

    const posAttr = geometry.attributes.position;
    const time = Date.now() * 0.001;

    for (let i = 0; i < PARTICLE_COUNT; i++) {
        const i3 = i * 3;
        
        const wakePulse = getWakePulseMultiplier(performance.now());
        const visualExpansion = wakePulse;
        const visualScale = 1.0;
        const noise = Math.sin(time + i) * 0.02 * visualExpansion;
        let targetX = originalPositions[i3] * visualExpansion * visualScale + noise;
        let targetY = originalPositions[i3 + 1] * visualExpansion * visualScale + noise;
        let targetZ = originalPositions[i3 + 2] * visualExpansion * visualScale;

        if (currentTemplate === "wake_activated") {
            const seed = (i * 0.61803398875) % 1;
            const angle = seed * Math.PI * 2;
            const verticalSeed = ((i * 73) % 1000) / 999;
            const cosPhi = verticalSeed * 2 - 1;
            const phi = Math.acos(THREE.MathUtils.clamp(cosPhi, -1, 1));
            const edgeSeed = ((i * 37) % 1000) / 999 - 0.5;
            const fold =
                Math.sin(angle * 4.0 + cosPhi * 5.0 + time * 2.3) * WAKE_SHELL_WOBBLE +
                Math.sin(angle * 9.0 - cosPhi * 3.2 - time * 3.6) * WAKE_SHELL_WOBBLE * 0.45;
            const membrane = Math.sin(time * 8.0 + i * 0.031) * 0.035;
            const shellRadius = WAKE_SHELL_RADIUS + fold + edgeSeed * 0.16 + membrane;
            targetX = shellRadius * Math.sin(phi) * Math.cos(angle) * visualExpansion * visualScale;
            targetY = shellRadius * Math.cos(phi) * 0.9 * visualExpansion * visualScale;
            targetZ = shellRadius * Math.sin(phi) * Math.sin(angle) * 0.72 * visualScale;
        }

        posAttr.array[i3] = THREE.MathUtils.lerp(posAttr.array[i3], targetX, morphSpeed);
        posAttr.array[i3+1] = THREE.MathUtils.lerp(posAttr.array[i3+1], targetY, morphSpeed);
        posAttr.array[i3+2] = THREE.MathUtils.lerp(posAttr.array[i3+2], targetZ, morphSpeed);
    }

    const wakeActive = performance.now() < wakePulseUntil;
    particleSystem.rotation.y += hoverModeActive ? 0.0014 : 0.002;
    particleSystem.rotation.x = THREE.MathUtils.lerp(particleSystem.rotation.x, 0, 0.05);
    material.opacity = wakeActive ? 0.96 : 0.8;
    material.size = wakeActive ? 0.028 : 0.02;
    particleSystem.position.x = THREE.MathUtils.lerp(particleSystem.position.x, 0, 0.12);
    particleSystem.position.y = THREE.MathUtils.lerp(particleSystem.position.y, 0, 0.12);
    posAttr.needsUpdate = true;
    renderer.render(scene, camera);
}

animate();

// Resize Handler
window.addEventListener('resize', () => {
    camera.aspect = window.innerWidth / window.innerHeight;
    camera.updateProjectionMatrix();
    renderer.setSize(window.innerWidth, window.innerHeight);
});
