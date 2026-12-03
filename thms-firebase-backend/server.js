const crypto = require('crypto');
const fs = require('fs');
const http = require('http');
const https = require('https');
const path = require('path');
const express = require('express');
const mqtt = require('mqtt');
const multer = require('multer');
require('dotenv').config({ path: path.join(__dirname, '.env') });

// ============================================================================
// CONFIGURATION (Environment variables take priority; defaults match gateway)
// ============================================================================
const CONFIG = {
  port: Number(process.env.PORT) || 3000,
  mqttBrokerUrl: process.env.MQTT_BROKER_URL || 'mqtts://otplai.com:8883',
  mqttUsername: process.env.MQTT_USERNAME || 'oxmo',
  mqttPassword: process.env.MQTT_PASSWORD || '123456789',
  mqttTopic: process.env.MQTT_TOPIC || 'transformer/+/rx',
  firebaseDbUrl: (process.env.FIREBASE_DB_URL || 'https://oxymora-gateway-default-rtdb.firebaseio.com').replace(/\/+$/, ''),
  firebaseAuth: process.env.FIREBASE_AUTH || '',
  otaAdminPass: (process.env.OTA_ADMIN_PASS || '').trim(),
  otaSessionSecret: (process.env.OTA_SESSION_SECRET || '').trim(),
  otaDeviceToken: (process.env.OTA_DEVICE_TOKEN || '').trim(),
  publicOtaUrl: (process.env.PUBLIC_OTA_URL || '').trim().replace(/\/+$/, ''),
  allowedOrigins: (process.env.ALLOWED_ORIGINS || '*').split(',').map((s) => s.trim()).filter(Boolean)
};

// ============================================================================
// OTA STORAGE & CONSTANTS
// ============================================================================
const MAX_OTA_APP_BYTES = 2031616; // Matches Arduino "No FS 4MB (2MB APP x2)" partition (0x1F0000)
const ADMIN_TOKEN_TTL_MS = 12 * 60 * 60 * 1000;
const OTA_DATA_DIR = path.join(__dirname, 'ota_data');
const FIRMWARE_DIR = path.join(OTA_DATA_DIR, 'firmware');
const TEMP_DIR = path.join(OTA_DATA_DIR, 'tmp');
const MANIFEST_PATH = path.join(OTA_DATA_DIR, 'manifest.json');
const DEVICES_PATH = path.join(OTA_DATA_DIR, 'devices.json');
const SESSION_SECRET_PATH = path.join(OTA_DATA_DIR, '.session_secret');

const SUPPORTED_BOARDS = {
  esp32: { label: 'ESP32 (Normal)', chipId: 0x0000 },
  esp32s3: { label: 'ESP32-S3', chipId: 0x0009 }
};

const CHIP_NAMES = {
  0x0000: 'ESP32',
  0x0002: 'ESP32-S2',
  0x0005: 'ESP32-C3',
  0x0009: 'ESP32-S3',
  0x000c: 'ESP32-C2',
  0x000d: 'ESP32-C6',
  0x0010: 'ESP32-H2'
};

for (const dir of [OTA_DATA_DIR, FIRMWARE_DIR, TEMP_DIR, ...Object.keys(SUPPORTED_BOARDS).map((b) => path.join(FIRMWARE_DIR, b))]) {
  fs.mkdirSync(dir, { recursive: true });
}

/** Resolve or persist HMAC signing secret so pm2 restarts keep valid sessions. */
function resolveSessionSecret() {
  if (CONFIG.otaSessionSecret) return CONFIG.otaSessionSecret;
  if (fs.existsSync(SESSION_SECRET_PATH)) {
    const existing = fs.readFileSync(SESSION_SECRET_PATH, 'utf8').trim();
    if (existing.length >= 32) return existing;
  }
  const generated = crypto.randomBytes(32).toString('hex');
  fs.writeFileSync(SESSION_SECRET_PATH, generated, { mode: 0o600 });
  return generated;
}

const SESSION_SECRET = resolveSessionSecret();

// ============================================================================
// RUNTIME TELEMETRY STATS & OTA STATE
// ============================================================================
const stats = {
  startedAt: new Date().toISOString(),
  mqttConnected: false,
  packetsReceived: 0,
  packetsSaved: 0,
  packetsFailed: 0,
  lastMac: null,
  lastSavedIst: null,
  lastTrigger: null,
  lastError: null
};

let lastTimestampMs = 0;
const mqttSeenDevices = new Map();

/** Format Unix ms into IST string matching index.html formatIndianTime(). */
function formatIndianTime(ms = Date.now()) {
  try {
    return new Date(ms).toLocaleString('en-IN', { timeZone: 'Asia/Kolkata', hour12: true });
  } catch {
    return new Date(ms).toISOString();
  }
}

/** Generate strictly monotonic millisecond key so simultaneous packets never overwrite. */
function nextTimestampKey() {
  const now = Date.now();
  lastTimestampMs = now > lastTimestampMs ? now : lastTimestampMs + 1;
  return lastTimestampMs;
}

/** Load or initialize persistent OTA manifest (releases + global active + per-MAC pins). */
function loadManifest() {
  const fallback = {
    boards: {
      esp32: { activeVersion: null, releases: [] },
      esp32s3: { activeVersion: null, releases: [] }
    },
    deviceTargets: {}
  };
  if (!fs.existsSync(MANIFEST_PATH)) return fallback;
  try {
    const parsed = JSON.parse(fs.readFileSync(MANIFEST_PATH, 'utf8'));
    parsed.boards = parsed.boards || {};
    for (const board of Object.keys(SUPPORTED_BOARDS)) {
      if (!parsed.boards[board]) parsed.boards[board] = { activeVersion: null, releases: [] };
      if (!Array.isArray(parsed.boards[board].releases)) parsed.boards[board].releases = [];
    }
    parsed.deviceTargets = parsed.deviceTargets && typeof parsed.deviceTargets === 'object' ? parsed.deviceTargets : {};
    return parsed;
  } catch {
    return fallback;
  }
}

function saveManifest() {
  fs.writeFileSync(MANIFEST_PATH, JSON.stringify(manifest, null, 2));
}

/** Load persisted OTA polling device list from disk so restarts keep MAC history. */
function loadOtaDevices() {
  const map = new Map();
  if (!fs.existsSync(DEVICES_PATH)) return map;
  try {
    const parsed = JSON.parse(fs.readFileSync(DEVICES_PATH, 'utf8'));
    for (const dev of Array.isArray(parsed) ? parsed : []) {
      if (dev?.deviceId) map.set(dev.deviceId, dev);
    }
  } catch {
    // Ignore corrupted cache file and rebuild cleanly from polls.
  }
  return map;
}

let devicesFlushTimer = null;
function scheduleDevicesSave() {
  if (devicesFlushTimer) return;
  devicesFlushTimer = setTimeout(() => {
    devicesFlushTimer = null;
    try {
      fs.writeFileSync(DEVICES_PATH, JSON.stringify(Array.from(otaDevices.values()), null, 2));
    } catch (err) {
      console.error('[OTA] Failed to persist devices.json:', err.message);
    }
  }, 1500);
}

let manifest = loadManifest();
const otaDevices = loadOtaDevices();

// ============================================================================
// OTA HELPERS (AUTH, VALIDATION, TARGET RESOLUTION)
// ============================================================================
function sha256Buf(str) {
  return crypto.createHash('sha256').update(String(str || ''), 'utf8').digest();
}

function timingSafeEqualStr(a, b) {
  return crypto.timingSafeEqual(sha256Buf(a), sha256Buf(b));
}

function createAdminToken() {
  const payload = Buffer.from(JSON.stringify({ sub: 'ota-admin', exp: Date.now() + ADMIN_TOKEN_TTL_MS })).toString('base64url');
  const sig = crypto.createHmac('sha256', SESSION_SECRET).update(payload).digest('base64url');
  return `${payload}.${sig}`;
}

function verifyAdminToken(token) {
  if (!token || typeof token !== 'string') return false;
  const parts = token.split('.');
  if (parts.length !== 2) return false;
  const [payloadB64, sigB64] = parts;
  const expectedSig = crypto.createHmac('sha256', SESSION_SECRET).update(payloadB64).digest('base64url');
  if (!timingSafeEqualStr(sigB64, expectedSig)) return false;
  try {
    const decoded = JSON.parse(Buffer.from(payloadB64, 'base64url').toString('utf8'));
    return decoded.sub === 'ota-admin' && Number(decoded.exp) > Date.now();
  } catch {
    return false;
  }
}

/** Protect admin-only endpoints; fails closed if OTA_ADMIN_PASS is not configured. */
function requireAdminAuth(req, res, next) {
  if (!CONFIG.otaAdminPass) {
    return res.status(503).json({
      error: 'OTA_ADMIN_PASS is not set in backend .env. Configure OTA_ADMIN_PASS and restart server.'
    });
  }
  const authHeader = (req.headers.authorization || '').toString();
  const bearerToken = authHeader.startsWith('Bearer ') ? authHeader.slice(7).trim() : '';
  const queryToken = (req.query.adminToken || '').toString().trim();
  const token = bearerToken || queryToken;
  if (!verifyAdminToken(token)) {
    return res.status(401).json({ error: 'Unauthorized: admin login required.' });
  }
  next();
}

/** Enforce optional ESP32 device token if OTA_DEVICE_TOKEN is configured. */
function checkDeviceAuth(req, res, next) {
  if (!CONFIG.otaDeviceToken) return next();
  const token = (req.headers['x-ota-token'] || req.query.token || '').toString().trim();
  if (!timingSafeEqualStr(token, CONFIG.otaDeviceToken)) {
    return res.status(401).json({ error: 'Unauthorized: invalid device OTA token' });
  }
  next();
}

function normalizeDeviceId(raw) {
  return String(raw || '').trim().toUpperCase().replace(/[^A-Z0-9_-]/g, '');
}

function normalizeDeviceIdList(input) {
  const items = Array.isArray(input) ? input : String(input || '').split(/[\s,;]+/);
  const unique = new Set();
  for (const item of items) {
    const clean = normalizeDeviceId(item);
    if (clean) unique.add(clean);
  }
  return Array.from(unique);
}

function sanitizeVersion(ver) {
  return String(ver || '').trim().replace(/[^a-zA-Z0-9._-]/g, '');
}

/** Compare dotted numeric versions (e.g. "1.1.3" vs "1.1.1"): returns 1, 0, or -1. */
function compareVersions(a, b) {
  const pa = String(a || '').replace(/^v/i, '').split('.').map((n) => parseInt(n, 10));
  const pb = String(b || '').replace(/^v/i, '').split('.').map((n) => parseInt(n, 10));
  const len = Math.max(pa.length, pb.length);
  for (let i = 0; i < len; i++) {
    const na = Number.isFinite(pa[i]) ? pa[i] : 0;
    const nb = Number.isFinite(pb[i]) ? pb[i] : 0;
    if (na > nb) return 1;
    if (na < nb) return -1;
  }
  return 0;
}

/** Resolve public URL respecting PUBLIC_OTA_URL or reverse-proxy headers. */
function getBaseUrl(req) {
  if (CONFIG.publicOtaUrl) return CONFIG.publicOtaUrl;
  const proto = (req.headers['x-forwarded-proto'] || req.protocol || 'http').toString().split(',')[0].trim();
  const host = (req.headers['x-forwarded-host'] || req.get('host') || `localhost:${CONFIG.port}`).toString().split(',')[0].trim();
  const prefix = (req.headers['x-forwarded-prefix'] || '').toString().split(',')[0].trim().replace(/\/+$/, '');
  return `${proto}://${host}${prefix}`;
}

/** Validate Espressif app binary header and target chip ID. */
function validateFirmwareBinary(filePath, targetBoard, originalName) {
  const stat = fs.statSync(filePath);
  if (stat.size < 65536) {
    throw new Error('File too small (< 64 KB). Upload compiled sketch .bin, not bootloader/partitions.');
  }
  if (stat.size > MAX_OTA_APP_BYTES) {
    throw new Error(`Firmware size (${stat.size} bytes) exceeds 2MB OTA partition limit (${MAX_OTA_APP_BYTES} bytes).`);
  }

  const fd = fs.openSync(filePath, 'r');
  const header = Buffer.alloc(48);
  try {
    fs.readSync(fd, header, 0, 48, 0);
  } finally {
    fs.closeSync(fd);
  }

  if (header[0] !== 0xe9) {
    throw new Error('Invalid ESP firmware binary (missing 0xE9 magic header). Export Compiled Binary from Arduino IDE.');
  }

  // esp_app_desc_t magic word 0xABCD5432 sits at offset 0x20 (32) in application binaries
  if (header.readUInt32LE(32) !== 0xabcd5432) {
    throw new Error(`File (${originalName}) is not an ESP32 Application .bin (do not upload .bootloader.bin or .merged.bin).`);
  }

  const chipId = header.readUInt16LE(12);
  const expected = SUPPORTED_BOARDS[targetBoard].chipId;
  if (chipId !== expected) {
    const actualName = CHIP_NAMES[chipId] || `Unknown (0x${chipId.toString(16)})`;
    throw new Error(`Wrong board binary! Compiled for ${actualName}, but target is "${SUPPORTED_BOARDS[targetBoard].label}".`);
  }

  return stat.size;
}

function computeHashes(filePath) {
  const buf = fs.readFileSync(filePath);
  return {
    md5: crypto.createHash('md5').update(buf).digest('hex'),
    sha256: crypto.createHash('sha256').update(buf).digest('hex')
  };
}

function findRelease(board, version) {
  const boardData = manifest.boards[board];
  if (!boardData || !version) return null;
  return boardData.releases.find((r) => r.version === version) || null;
}

/** Resolve whether a specific device gets a pinned target or the board's global release. */
function resolveTargetForDevice(deviceId, board) {
  const pin = manifest.deviceTargets[deviceId];
  if (pin && pin.board === board) {
    const pinnedRelease = findRelease(board, pin.version);
    if (pinnedRelease) {
      return { mode: 'PINNED', release: pinnedRelease };
    }
  }
  const activeVer = manifest.boards[board]?.activeVersion;
  const globalRelease = activeVer ? findRelease(board, activeVer) : null;
  return { mode: 'ALL', release: globalRelease };
}

/** Apply release deployment either board-wide (ALL) or to specific MAC IDs. */
function applyTargetDeployment(board, version, { targetMode = 'all', deviceIds = [], clearPins = true }) {
  const release = findRelease(board, version);
  if (!release) {
    throw new Error(`Version ${version} not found for ${board}.`);
  }

  if (targetMode === 'selected') {
    const cleanIds = normalizeDeviceIdList(deviceIds);
    if (cleanIds.length === 0) {
      throw new Error('Select or enter at least one valid Device MAC ID for targeted OTA.');
    }
    const nowIst = formatIndianTime();
    for (const id of cleanIds) {
      manifest.deviceTargets[id] = { board, version, updatedAtIst: nowIst };
    }
    return { targetMode: 'selected', updatedDevices: cleanIds };
  }

  manifest.boards[board].activeVersion = version;
  if (clearPins) {
    for (const [id, pin] of Object.entries(manifest.deviceTargets)) {
      if (pin.board === board) delete manifest.deviceTargets[id];
    }
  }
  return { targetMode: 'all', activeVersion: version };
}

// ============================================================================
// MQTT-TO-FIREBASE TELEMETRY BRIDGE
// ============================================================================
function buildTelemetryRecord(mac, data, timestampMs) {
  return {
    ist_time: formatIndianTime(timestampMs),
    dev_time: data.sys?.timestamp || 'N/A',
    mac,
    trigger: data.sys?.trigger || 'UNKNOWN',
    csq: data.sys?.csq || 0,
    rssi: data.sys?.rssi || 0,
    di1: data.digital_input?.di1 || 0,
    di2: data.digital_input?.di2 || 0,
    di3: data.digital_input?.di3 || 0,
    di4: data.digital_input?.di4 || 0,
    di5: data.digital_input?.di5 || 0,
    di6: data.digital_input?.di6 || 0,
    ana_ma: data.analog?.mA_val || 0,
    ana_adc: data.analog?.raw_adc || 0,
    env_valid: Boolean(data.environment?.valid),
    env_temp: data.environment?.temp ?? null,
    env_hum: data.environment?.humidity ?? null,
    oltc_tap: data.oltc?.current_tap || 0,
    oltc_volt: data.oltc?.tap_voltage || 0,
    oltc_cnt: data.oltc?.tap_counter || 0,
    tpr_oil: data.tpr702?.oil_temp || 0,
    tpr_hv: data.tpr702?.hv_temp || 0,
    tpr_lv: data.tpr702?.lv_temp || 0,
    m1: data.meter1 || {},
    m2: data.meter2 || {}
  };
}

function putJsonRequest(targetUrl, payloadObj) {
  return new Promise((resolve, reject) => {
    const parsed = new URL(targetUrl);
    const transport = parsed.protocol === 'https:' ? https : http;
    const body = JSON.stringify(payloadObj);

    const req = transport.request(
      {
        hostname: parsed.hostname,
        port: parsed.port || (parsed.protocol === 'https:' ? 443 : 80),
        path: `${parsed.pathname}${parsed.search}`,
        method: 'PUT',
        timeout: 10000,
        headers: {
          'Content-Type': 'application/json',
          'Content-Length': Buffer.byteLength(body)
        }
      },
      (res) => {
        let chunks = '';
        res.on('data', (d) => { chunks += d; });
        res.on('end', () => {
          if (res.statusCode >= 200 && res.statusCode < 300) {
            resolve(chunks);
          } else {
            reject(new Error(`HTTP ${res.statusCode}: ${chunks}`));
          }
        });
      }
    );

    req.on('timeout', () => req.destroy(new Error('Request timeout (10s)')));
    req.on('error', reject);
    req.write(body);
    req.end();
  });
}

async function saveToFirebase(mac, record, timestampMs, attempt = 1) {
  const authQuery = CONFIG.firebaseAuth ? `?auth=${encodeURIComponent(CONFIG.firebaseAuth)}` : '';
  const url = `${CONFIG.firebaseDbUrl}/telemetry_history/${encodeURIComponent(mac)}/${timestampMs}.json${authQuery}`;

  try {
    await putJsonRequest(url, record);
    stats.packetsSaved += 1;
    stats.lastMac = mac;
    stats.lastSavedIst = record.ist_time;
    stats.lastTrigger = record.trigger;
    stats.lastError = null;
    console.log(`[SAVED] MAC=${mac} | Trigger=${record.trigger} | IST=${record.ist_time}`);
  } catch (err) {
    if (attempt < 2) {
      setTimeout(() => saveToFirebase(mac, record, timestampMs, attempt + 1), 2000);
      return;
    }
    stats.packetsFailed += 1;
    stats.lastError = `${formatIndianTime()} - ${err.message}`;
    console.error(`[FIREBASE ERROR] MAC=${mac}: ${err.message}`);
  }
}

function startMqttBridge() {
  const clientId = `THMS_BRIDGE_${Math.random().toString(16).slice(2, 10)}`;
  console.log(`[MQTT] Connecting to ${CONFIG.mqttBrokerUrl} (topic: ${CONFIG.mqttTopic})...`);

  const client = mqtt.connect(CONFIG.mqttBrokerUrl, {
    clientId,
    username: CONFIG.mqttUsername,
    password: CONFIG.mqttPassword,
    reconnectPeriod: 5000,
    connectTimeout: 15000,
    rejectUnauthorized: false // Matches ESP32 secureClient.setInsecure()
  });

  client.on('connect', () => {
    stats.mqttConnected = true;
    console.log('[MQTT] Connected! Subscribing to:', CONFIG.mqttTopic);
    client.subscribe(CONFIG.mqttTopic, { qos: 0 }, (err) => {
      if (err) {
        stats.lastError = `Subscribe error: ${err.message}`;
        console.error('[MQTT] Subscribe error:', err.message);
      }
    });
  });

  client.on('reconnect', () => {
    stats.mqttConnected = false;
    console.log('[MQTT] Reconnecting...');
  });

  client.on('offline', () => {
    stats.mqttConnected = false;
  });

  client.on('error', (err) => {
    stats.lastError = `MQTT error: ${err.message}`;
    console.error('[MQTT] Error:', err.message);
  });

  client.on('message', (topic, payload) => {
    stats.packetsReceived += 1;
    try {
      const parts = topic.split('/');
      const mac = normalizeDeviceId(parts[1]) || 'UNKNOWN';
      const data = JSON.parse(payload.toString('utf8'));
      const tsKey = nextTimestampKey();
      const record = buildTelemetryRecord(mac, data, tsKey);

      mqttSeenDevices.set(mac, {
        deviceId: mac,
        fwVersion: data.sys?.fw_version || null,
        otaSlot: data.sys?.ota_slot || null,
        activeNet: data.sys?.active_net || null,
        rssi: data.sys?.rssi ?? null,
        freeHeap: data.sys?.free_heap ?? null,
        lastMqttIst: record.ist_time
      });

      saveToFirebase(mac, record, tsKey);
    } catch (err) {
      stats.packetsFailed += 1;
      stats.lastError = `Parse error on ${topic}: ${err.message}`;
      console.error('[MQTT] Invalid JSON payload:', err.message);
    }
  });
}

// ============================================================================
// EXPRESS HTTP SERVER (HEALTH, TELEMETRY STATUS & SECURE OTA APIS)
// ============================================================================
const upload = multer({
  dest: TEMP_DIR,
  limits: { fileSize: 8 * 1024 * 1024 }
});

const app = express();
app.set('trust proxy', true);
app.use(express.json());

app.use((req, res, next) => {
  const origin = req.headers.origin;
  if (CONFIG.allowedOrigins.includes('*')) {
    res.setHeader('Access-Control-Allow-Origin', origin || '*');
  } else if (origin && CONFIG.allowedOrigins.includes(origin)) {
    res.setHeader('Access-Control-Allow-Origin', origin);
  }
  res.setHeader('Access-Control-Allow-Methods', 'GET, POST, DELETE, OPTIONS');
  res.setHeader('Access-Control-Allow-Headers', 'Content-Type, Authorization, x-ota-token');
  if (req.method === 'OPTIONS') return res.sendStatus(204);
  next();
});

app.get('/health', (_req, res) => {
  res.status(200).json({
    status: 'ok',
    mqtt_connected: stats.mqttConnected,
    uptime_seconds: Math.floor(process.uptime()),
    packets_saved: stats.packetsSaved,
    last_saved_ist: stats.lastSavedIst
  });
});

app.get('/status', (_req, res) => {
  res.status(200).json({ ...stats, uptime_seconds: Math.floor(process.uptime()) });
});

app.get('/', (_req, res) => {
  const badgeColor = stats.mqttConnected ? '#16a34a' : '#dc2626';
  const badgeText = stats.mqttConnected ? 'CONNECTED' : 'DISCONNECTED';
  res.status(200).send(`<!DOCTYPE html>
<html lang="en">
<head><meta charset="utf-8"><meta http-equiv="refresh" content="15"><title>THMS 24/7 Bridge & OTA Server</title></head>
<body style="font-family:Segoe UI,sans-serif;background:#0f172a;color:#f8fafc;padding:32px;max-width:680px;margin:auto;">
  <h2 style="margin-top:0;">THMS 24/7 MQTT-to-Firebase Bridge &amp; OTA Server</h2>
  <p>MQTT Status: <span style="background:${badgeColor};padding:4px 10px;border-radius:6px;font-weight:bold;">${badgeText}</span></p>
  <ul style="line-height:1.9;background:#1e293b;padding:20px 32px;border-radius:10px;list-style:square;">
    <li><strong>Broker:</strong> ${CONFIG.mqttBrokerUrl}</li>
    <li><strong>Topic:</strong> ${CONFIG.mqttTopic}</li>
    <li><strong>Firebase DB:</strong> ${CONFIG.firebaseDbUrl}</li>
    <li><strong>Packets Received:</strong> ${stats.packetsReceived}</li>
    <li><strong>Packets Saved:</strong> ${stats.packetsSaved}</li>
    <li><strong>Packets Failed:</strong> ${stats.packetsFailed}</li>
    <li><strong>Last MAC:</strong> ${stats.lastMac || 'Waiting...'}</li>
    <li><strong>Last Saved (IST):</strong> ${stats.lastSavedIst || 'Waiting...'}</li>
    <li><strong>Last Trigger:</strong> ${stats.lastTrigger || '--'}</li>
    <li><strong>OTA Admin Auth:</strong> ${CONFIG.otaAdminPass ? 'Configured ✅' : 'NOT SET (Set OTA_ADMIN_PASS in .env)'}</li>
    <li><strong>Device Token Auth:</strong> ${CONFIG.otaDeviceToken ? 'Enabled 🔒' : 'Disabled'}</li>
    <li><strong>Uptime (sec):</strong> ${Math.floor(process.uptime())}</li>
    <li><strong>Last Error:</strong> ${stats.lastError || 'None'}</li>
  </ul>
</body>
</html>`);
});

/** Serve standalone ota-admin.html when deployed alongside repo root or backend folder. */
app.get(['/ota-admin', '/ota-admin.html'], (_req, res) => {
  const candidates = [
    path.join(__dirname, '..', 'ota-admin.html'),
    path.join(__dirname, 'ota-admin.html')
  ];
  const found = candidates.find((p) => fs.existsSync(p));
  if (!found) {
    return res.status(404).send('ota-admin.html not found on backend host; open ota-admin.html from your THMS dashboard.');
  }
  res.sendFile(found);
});

// ----------------------------------------------------------------------------
// ADMIN-ONLY OTA ENDPOINTS (Require Login Bearer Token)
// ----------------------------------------------------------------------------
app.post('/api/ota/admin/login', (req, res) => {
  if (!CONFIG.otaAdminPass) {
    return res.status(503).json({
      error: 'OTA_ADMIN_PASS is not set in backend .env. Configure OTA_ADMIN_PASS on server first.'
    });
  }
  const password = String(req.body?.password || '');
  if (!timingSafeEqualStr(password, CONFIG.otaAdminPass)) {
    return res.status(401).json({ error: 'Invalid admin password.' });
  }
  res.json({
    ok: true,
    token: createAdminToken(),
    expiresInMs: ADMIN_TOKEN_TTL_MS
  });
});

app.get('/api/ota/state', requireAdminAuth, (req, res) => {
  const knownMacs = new Set([
    ...otaDevices.keys(),
    ...Object.keys(manifest.deviceTargets),
    ...mqttSeenDevices.keys()
  ]);

  const deviceList = Array.from(knownMacs).map((mac) => {
    const polled = otaDevices.get(mac) || {};
    const mqttInfo = mqttSeenDevices.get(mac) || {};
    const pin = manifest.deviceTargets[mac] || null;
    const board = polled.board || pin?.board || 'esp32s3';
    const resolved = resolveTargetForDevice(mac, board);
    const currentVersion = polled.currentVersion || mqttInfo.fwVersion || '-';
    return {
      deviceId: mac,
      board,
      currentVersion,
      partition: polled.partition || mqttInfo.otaSlot || '-',
      activeNet: mqttInfo.activeNet || '-',
      rssi: polled.rssi ?? mqttInfo.rssi ?? null,
      freeHeap: polled.freeHeap ?? mqttInfo.freeHeap ?? null,
      ip: polled.ip || '-',
      status: polled.status || (mqttInfo.lastMqttIst ? 'MQTT_ONLY' : 'PINNED_ONLY'),
      lastError: polled.lastError || '',
      lastSeenIst: polled.lastSeenIst || mqttInfo.lastMqttIst || '-',
      lastSeenMs: polled.lastSeenMs || 0,
      targetMode: pin ? 'PINNED' : 'ALL',
      targetVersion: resolved.release?.version || null
    };
  }).sort((a, b) => b.lastSeenMs - a.lastSeenMs || a.deviceId.localeCompare(b.deviceId));

  res.json({
    serverTimeIst: formatIndianTime(),
    baseUrl: getBaseUrl(req),
    maxAppBytes: MAX_OTA_APP_BYTES,
    deviceTokenEnabled: Boolean(CONFIG.otaDeviceToken),
    boards: manifest.boards,
    deviceTargets: manifest.deviceTargets,
    devices: deviceList
  });
});

app.post('/api/ota/upload', requireAdminAuth, upload.single('firmware'), (req, res) => {
  const tempPath = req.file?.path;
  try {
    if (!req.file) {
      return res.status(400).json({ error: 'Please choose a compiled .bin firmware file.' });
    }
    const board = String(req.body.board || '').trim();
    if (!SUPPORTED_BOARDS[board]) {
      return res.status(400).json({ error: 'Invalid board target. Choose esp32 or esp32s3.' });
    }
    const version = sanitizeVersion(req.body.version);
    if (!version) {
      return res.status(400).json({ error: 'Version is required (e.g. 1.1.0).' });
    }

    const targetMode = String(req.body.targetMode || 'all').trim();
    const clearPins = req.body.clearPins !== 'false';
    const rawTargets = req.body.targetDevices || req.body.deviceIds || '';
    let parsedTargets = rawTargets;
    if (typeof rawTargets === 'string' && rawTargets.trim().startsWith('[')) {
      parsedTargets = JSON.parse(rawTargets);
    }
    if (targetMode === 'selected' && normalizeDeviceIdList(parsedTargets).length === 0) {
      return res.status(400).json({ error: 'Select or enter at least one MAC ID for targeted upload.' });
    }

    const notes = String(req.body.notes || '').trim().slice(0, 200);
    const size = validateFirmwareBinary(tempPath, board, req.file.originalname);
    const { md5, sha256 } = computeHashes(tempPath);

    const safeFileName = `${board}_v${version}_${Date.now()}.bin`;
    const destPath = path.join(FIRMWARE_DIR, board, safeFileName);
    fs.renameSync(tempPath, destPath);

    const boardData = manifest.boards[board];
    const existingIdx = boardData.releases.findIndex((r) => r.version === version);
    if (existingIdx !== -1) {
      const oldPath = path.join(FIRMWARE_DIR, board, boardData.releases[existingIdx].fileName);
      if (fs.existsSync(oldPath)) fs.unlinkSync(oldPath);
      boardData.releases.splice(existingIdx, 1);
    }

    const release = {
      version,
      board,
      fileName: safeFileName,
      originalName: req.file.originalname,
      size,
      md5,
      sha256,
      notes,
      uploadedAtIst: formatIndianTime(),
      uploadedAtIso: new Date().toISOString()
    };

    boardData.releases.unshift(release);

    let deployment = { targetMode: 'stored' };
    if (req.body.activate !== 'false') {
      deployment = applyTargetDeployment(board, version, {
        targetMode,
        deviceIds: parsedTargets,
        clearPins
      });
    }
    saveManifest();

    res.json({
      ok: true,
      release,
      activeVersion: boardData.activeVersion,
      deviceTargets: manifest.deviceTargets,
      deployment
    });
  } catch (err) {
    if (tempPath && fs.existsSync(tempPath)) fs.unlinkSync(tempPath);
    res.status(400).json({ error: err.message });
  }
});

/** Deploy or roll back any stored firmware version to ALL devices or specific MAC(s). */
app.post('/api/ota/activate', requireAdminAuth, (req, res) => {
  try {
    const { board, version, targetMode = 'all', deviceIds = [], clearPins = true } = req.body || {};
    if (!SUPPORTED_BOARDS[board]) {
      return res.status(400).json({ error: 'Invalid board target.' });
    }
    const deployment = applyTargetDeployment(board, sanitizeVersion(version), {
      targetMode,
      deviceIds,
      clearPins
    });
    saveManifest();
    res.json({
      ok: true,
      board,
      activeVersion: manifest.boards[board].activeVersion,
      deviceTargets: manifest.deviceTargets,
      deployment
    });
  } catch (err) {
    res.status(400).json({ error: err.message });
  }
});

/** Remove a per-MAC firmware pin so the device follows its board-wide ALL version again. */
app.delete('/api/ota/target/:deviceId', requireAdminAuth, (req, res) => {
  const mac = normalizeDeviceId(req.params.deviceId);
  if (!mac || !manifest.deviceTargets[mac]) {
    return res.status(404).json({ error: `No pin found for ${mac || 'device'}.` });
  }
  delete manifest.deviceTargets[mac];
  saveManifest();
  res.json({ ok: true, deviceTargets: manifest.deviceTargets });
});

app.delete('/api/ota/release', requireAdminAuth, (req, res) => {
  const { board, version } = req.body || {};
  if (!SUPPORTED_BOARDS[board]) {
    return res.status(400).json({ error: 'Invalid board target.' });
  }
  const boardData = manifest.boards[board];
  const idx = boardData.releases.findIndex((r) => r.version === version);
  if (idx === -1) {
    return res.status(404).json({ error: 'Release not found.' });
  }
  const [removed] = boardData.releases.splice(idx, 1);
  const filePath = path.join(FIRMWARE_DIR, board, removed.fileName);
  if (fs.existsSync(filePath)) fs.unlinkSync(filePath);

  if (boardData.activeVersion === version) {
    // Pause rollout instead of silently falling back and downgrading devices to an older build.
    boardData.activeVersion = null;
  }
  for (const [id, pin] of Object.entries(manifest.deviceTargets)) {
    if (pin.board === board && pin.version === version) {
      delete manifest.deviceTargets[id];
    }
  }
  saveManifest();
  res.json({ ok: true, activeVersion: boardData.activeVersion, deviceTargets: manifest.deviceTargets });
});

app.get('/api/ota/admin/download/:board/:filename', requireAdminAuth, (req, res) => {
  const { board, filename } = req.params;
  if (!SUPPORTED_BOARDS[board]) return res.status(400).send('Invalid board');
  const safeName = path.basename(filename);
  const filePath = path.join(FIRMWARE_DIR, board, safeName);
  if (!fs.existsSync(filePath)) return res.status(404).send('Firmware not found');
  res.download(filePath, safeName);
});

// ----------------------------------------------------------------------------
// ESP32 DEVICE OTA ENDPOINTS (Optional Device Token via x-ota-token)
// ----------------------------------------------------------------------------
app.get('/api/ota/check', checkDeviceAuth, (req, res) => {
  const board = String(req.query.board || 'esp32').trim();
  if (!SUPPORTED_BOARDS[board]) {
    return res.status(400).json({ error: `Unsupported board: ${board}` });
  }

  const deviceId = normalizeDeviceId(req.query.deviceId || 'UNKNOWN') || 'UNKNOWN';
  const currentVersion = String(req.query.version || '0.0.0').trim();
  const resolved = resolveTargetForDevice(deviceId, board);
  const targetRelease = resolved.release;
  const updateAvailable = Boolean(
    targetRelease && (
      resolved.mode === 'PINNED'
        ? targetRelease.version !== currentVersion
        : compareVersions(targetRelease.version, currentVersion) > 0
    )
  );

  const clientIp = (req.headers['x-forwarded-for'] || req.socket.remoteAddress || '').toString().split(',')[0].trim();
  const prev = otaDevices.get(deviceId) || {};
  otaDevices.set(deviceId, {
    deviceId,
    board,
    currentVersion,
    partition: String(req.query.partition || prev.partition || '-'),
    rssi: req.query.rssi !== undefined ? Number(req.query.rssi) : prev.rssi ?? null,
    freeHeap: req.query.freeHeap !== undefined ? Number(req.query.freeHeap) : prev.freeHeap ?? null,
    ip: clientIp,
    status: updateAvailable ? 'UPDATE_AVAILABLE' : 'UP_TO_DATE',
    lastError: prev.lastError || '',
    lastSeenIst: formatIndianTime(),
    lastSeenMs: Date.now()
  });
  scheduleDevicesSave();

  if (!targetRelease) {
    return res.json({
      updateAvailable: false,
      board,
      targetMode: resolved.mode,
      message: 'No active firmware configured for this device/board yet.'
    });
  }

  const downloadUrl = `${getBaseUrl(req)}/api/ota/firmware/${encodeURIComponent(board)}/${encodeURIComponent(targetRelease.fileName)}`;
  res.json({
    updateAvailable,
    board,
    targetMode: resolved.mode,
    currentVersion,
    latestVersion: targetRelease.version,
    size: targetRelease.size,
    md5: targetRelease.md5,
    notes: targetRelease.notes,
    downloadUrl
  });
});

app.get('/api/ota/firmware/:board/:filename', checkDeviceAuth, (req, res) => {
  const { board, filename } = req.params;
  if (!SUPPORTED_BOARDS[board]) return res.status(400).send('Invalid board');
  const safeName = path.basename(filename);
  const filePath = path.join(FIRMWARE_DIR, board, safeName);
  if (!fs.existsSync(filePath)) return res.status(404).send('Firmware not found');

  const stat = fs.statSync(filePath);
  res.setHeader('Content-Type', 'application/octet-stream');
  res.setHeader('Content-Length', stat.size);
  res.setHeader('Content-Disposition', `attachment; filename="${safeName}"`);
  fs.createReadStream(filePath).pipe(res);
});

app.post('/api/ota/status', checkDeviceAuth, (req, res) => {
  const { deviceId: rawId, board, version, partition, status, message } = req.body || {};
  const deviceId = normalizeDeviceId(rawId);
  if (!deviceId) {
    return res.status(400).json({ error: 'deviceId is required' });
  }
  const prev = otaDevices.get(deviceId) || {};
  otaDevices.set(deviceId, {
    ...prev,
    deviceId,
    board: board || prev.board || 'esp32',
    currentVersion: version || prev.currentVersion || '-',
    partition: partition || prev.partition || '-',
    status: status || 'INFO',
    lastError: status === 'FAILED' ? String(message || '') : '',
    lastSeenIst: formatIndianTime(),
    lastSeenMs: Date.now()
  });
  scheduleDevicesSave();
  res.json({ ok: true });
});

app.listen(CONFIG.port, '0.0.0.0', () => {
  console.log(`[HTTP] THMS Bridge & OTA Server listening on port ${CONFIG.port}`);
  console.log(`[OTA] Storage directory: ${OTA_DATA_DIR}`);
  if (!CONFIG.otaAdminPass) {
    console.warn('[OTA WARNING] OTA_ADMIN_PASS is not set in .env! Admin login is disabled until OTA_ADMIN_PASS is configured.');
  }
  if (!CONFIG.otaDeviceToken) {
    console.warn('[OTA INFO] OTA_DEVICE_TOKEN is empty (device endpoints open until token is set in .env & ESP32).');
  }
  startMqttBridge();
});
