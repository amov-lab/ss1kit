<template>
  <div class="livo">
    <div class="scene" ref="sceneEl">
      <div class="overlay">
        <div>地图 {{ fmtInt(mapCount) }} 点 · 轨迹 {{ trajLen.toFixed(1) }} m</div>
        <div v-if="pose">位置 [{{ pose.x.toFixed(2) }}, {{ pose.y.toFixed(2) }}, {{ pose.z.toFixed(2) }}]</div>
        <div v-if="loadingMap">正在加载地图…</div>
      </div>
      <div class="view-tools">
        <el-checkbox v-model="follow" size="small">跟随</el-checkbox>
        <el-checkbox v-model="heightColor" size="small" @change="recolor">高度着色</el-checkbox>
        <span class="lbl">点大小</span>
        <el-slider v-model="pointSize" :min="1" :max="6" :step="0.5" size="small" style="width:90px" @input="applyPointSize" />
        <el-button size="small" @click="resetView">视角复位</el-button>
        <el-button size="small" @click="reloadMap(true)">重新加载地图</el-button>
      </div>
    </div>

    <div class="side">
      <el-card shadow="never" class="card">
        <template #header><b>FAST-LIVO2</b>
          <el-tag :type="phaseTag" size="small" style="margin-left:8px">{{ phaseText }}</el-tag>
          <router-link to="/rviz" class="rviz-link">原 RViz/RQT 页面</router-link>
        </template>
        <div class="row">
          <el-checkbox v-model="opts.save_map" :disabled="busy">停止时保存地图</el-checkbox>
          <span class="lbl">图像</span>
          <el-select v-model="opts.img_skip" size="small" style="width:118px" :disabled="busy">
            <el-option :value="2" label="隔帧 (10 Hz)" /><el-option :value="1" label="每帧 (20 Hz)" />
          </el-select>
        </div>
        <div class="row">
          <el-checkbox v-model="opts.record" :disabled="busy">同时录全量数据包</el-checkbox>
          <span class="lbl">最长</span>
          <el-input-number v-model="recMin" :min="1" :max="30" size="small" style="width:90px" :disabled="busy" /> <span class="lbl">分钟</span>
        </div>
        <div class="row">
          <el-button type="success" :disabled="busy || st.phase === 'stopping'" :loading="starting" @click="start(false)">启动</el-button>
          <el-button type="danger" :disabled="!busy" :loading="st.phase === 'stopping'" @click="stop">停止{{ opts.save_map ? '并保存地图' : '' }}</el-button>
        </div>
        <div v-if="st.message" class="msg">{{ st.message }}</div>
        <div v-if="st.hostid && !st.hostid.ok" class="warn">
          DDS 主机 ID 不一致（{{ st.hostid.driver }} / {{ st.hostid.new_process }}）：{{ st.hostid.hint }}
          <el-button size="small" @click="restartDriver" :loading="restarting">重启驱动</el-button>
          <el-button size="small" @click="start(true)" :disabled="busy">仍然启动</el-button>
        </div>
      </el-card>

      <el-card shadow="never" class="card">
        <template #header><b>运行状态</b></template>
        <table class="kv">
          <tr><td>运行时间</td><td>{{ runTime }}</td></tr>
          <tr><td>雷达/IMU 不同步</td><td :class="{ bad: busy && st.not_synced > 0 }">{{ busy ? st.not_synced : '-' }}</td></tr>
          <tr><td>丢弃图像</td><td>{{ busy ? st.img_dropped : '-' }}</td></tr>
          <tr v-for="(v, k) in diagKV" :key="k"><td>{{ k }}</td><td>{{ v }}</td></tr>
          <tr><td>CPU 负载 / 温度</td><td>{{ sys.load ? sys.load[0] : '-' }} / <span :class="{ bad: sys.temp_c > 85 }">{{ sys.temp_c ?? '-' }} °C</span></td></tr>
          <tr><td>内存 / 磁盘剩余</td><td>{{ sys.mem_used_pct ?? '-' }}% / {{ sys.disk_free_gb ?? '-' }} GB</td></tr>
          <tr><td>SS1 驱动</td><td :class="{ bad: sys.driver !== 'active' }">{{ sys.driver || '-' }}</td></tr>
        </table>
      </el-card>

      <el-card shadow="never" class="card">
        <template #header><b>录包</b>
          <el-button size="small" style="float:right" v-if="!rec" @click="recordStart">开始录包</el-button>
          <el-button size="small" style="float:right" v-else type="warning" @click="recordStop" :loading="recStopping">停止录包</el-button>
        </template>
        <div v-if="rec" class="small">{{ rec.name }} · {{ rec.size_gb }} GB · {{ rec.alive ? '录制中' : '已结束' }}<br>{{ rec.progress }}</div>
        <div v-else class="small muted">未在录包（数据包保存在 S1 的 ~/bags/）</div>
      </el-card>

      <el-card shadow="never" class="card">
        <template #header><b>相机</b><span class="small muted" style="margin-left:8px">/rgb_img/jpeg</span></template>
        <img v-if="img" :src="img" class="cam" />
        <div v-else class="small muted">FAST-LIVO2 运行后显示上色用的图像</div>
      </el-card>

      <el-card shadow="never" class="card">
        <template #header><b>已保存的地图</b><el-button size="small" style="float:right" @click="loadMaps">刷新</el-button></template>
        <div v-for="m in maps.slice(0, 8)" :key="m.run" class="map-row">
          <div class="small"><b>{{ m.run }}</b> <span class="muted">{{ new Date(m.time * 1000).toLocaleString() }}</span></div>
          <a v-for="f in m.files" :key="f.name" :href="`/api/v1/fastlivo/maps/${m.run}/${f.name}`" class="dl">{{ f.name }} ({{ f.mb }} MB)</a>
        </div>
        <div v-if="!maps.length" class="small muted">还没有保存的地图</div>
      </el-card>
    </div>
  </div>
</template>

<script setup>
import { ref, reactive, computed, onMounted, onBeforeUnmount, watch } from 'vue'
import { ElMessage } from 'element-plus'
import * as THREE from 'three'
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js'
import { useConnectionStore } from '../../composables/useConnectionStore'

const MAXP = 3_000_000, MAXT = 200_000
const api = (p, o) => fetch('/api/v1/fastlivo' + p, o).then(async r => {
  const t = await r.text(); let j = null; try { j = JSON.parse(t) } catch (e) { j = t }
  if (!r.ok) throw new Error((j && j.detail) || r.statusText); return j
})
const conn = useConnectionStore()

// ------------------------------------------------------------------ state
const st = ref({ phase: 'idle' }); const maps = ref([]); const img = ref('')
const opts = reactive({ save_map: true, img_skip: 2, record: true }); const recMin = ref(15)
const starting = ref(false), restarting = ref(false), recStopping = ref(false), loadingMap = ref(false)
const follow = ref(false), heightColor = ref(false), pointSize = ref(2)
const mapCount = ref(0), trajLen = ref(0), pose = ref(null)
const busy = computed(() => ['running', 'starting', 'stopping', 'crashed'].includes(st.value.phase))
const sys = computed(() => st.value.system || {})
const rec = computed(() => st.value.record || null)
const phaseText = computed(() => ({ idle: '未运行', starting: '启动中', running: '运行中', stopping: '停止中', crashed: '已异常退出' })[st.value.phase] || st.value.phase)
const phaseTag = computed(() => ({ running: 'success', stopping: 'warning', crashed: 'danger' })[st.value.phase] || 'info')
const runTime = computed(() => {
  if (!busy.value || !st.value.started) return '-'
  const s = Math.max(0, Math.round(now.value + clockOffset.value - st.value.started)); return `${Math.floor(s / 60)} 分 ${s % 60} 秒`
})
const diagKV = computed(() => {
  const d = busy.value ? (st.value.diag || '') : ''; const kv = {}
  for (const [, k, v] of d.matchAll(/(\w+)=([\w.()]+)/g)) kv[k] = v
  const pick = { voxel_map: '雷达地图体素', visual_pts: '视觉地图点', imu: 'IMU 缓冲', img: '图像缓冲' }
  const out = {}; for (const k in pick) if (k in kv) out[pick[k]] = kv[k]
  return out
})
const now = ref(Date.now() / 1000)
const clockOffset = ref(0)   // S1 clock - browser clock (the S1 clock is not synchronized)
const fmtInt = n => n.toLocaleString()

// ------------------------------------------------------------------ three.js scene (ROS: z up)
const sceneEl = ref(null)
let renderer, scene, camera, controls, raf, points, posArr, colArr, traj, trajArr, trajN = 0, axes, ro
let count = 0, lastT = null, session = null, queue = []
let dirty = true; const redraw = () => { dirty = true }   // render on demand (software WebGL on PCs without a GPU driver)
// UI colors as written (the renderer outputs without sRGB encoding, so colors are given as display values)
const ui = hex => new THREE.Color().setHex(hex, THREE.LinearSRGBColorSpace)
function initScene() {
  const el = sceneEl.value
  renderer = new THREE.WebGLRenderer({ antialias: false, powerPreference: 'high-performance' }); renderer.setPixelRatio(Math.min(window.devicePixelRatio, 1.5))
  // point colors are camera sRGB bytes: show them as they are (three.js would treat them as linear and encode to sRGB again -> washed out)
  renderer.outputColorSpace = THREE.LinearSRGBColorSpace
  el.appendChild(renderer.domElement)
  scene = new THREE.Scene(); scene.background = ui(0x14181f)
  camera = new THREE.PerspectiveCamera(60, 1, 0.05, 500); camera.up.set(0, 0, 1)
  controls = new OrbitControls(camera, renderer.domElement); controls.enableDamping = false; controls.addEventListener('change', redraw)
  const grid = new THREE.GridHelper(40, 40, ui(0x3a4250), ui(0x262c36)); grid.rotateX(Math.PI / 2); scene.add(grid)
  scene.add(new THREE.AxesHelper(1))
  posArr = new Float32Array(MAXP * 3); colArr = new Uint8Array(MAXP * 3)
  const g = new THREE.BufferGeometry()
  g.setAttribute('position', new THREE.BufferAttribute(posArr, 3).setUsage(THREE.DynamicDrawUsage))
  g.setAttribute('color', new THREE.BufferAttribute(colArr, 3, true).setUsage(THREE.DynamicDrawUsage))
  g.setDrawRange(0, 0)
  points = new THREE.Points(g, new THREE.PointsMaterial({ size: pointSize.value, sizeAttenuation: false, vertexColors: true }))
  points.frustumCulled = false; scene.add(points)
  trajArr = new Float32Array(MAXT * 3)
  const tg = new THREE.BufferGeometry(); tg.setAttribute('position', new THREE.BufferAttribute(trajArr, 3).setUsage(THREE.DynamicDrawUsage)); tg.setDrawRange(0, 0)
  traj = new THREE.Line(tg, new THREE.LineBasicMaterial({ color: ui(0x4fc3f7) })); traj.frustumCulled = false; scene.add(traj)
  axes = new THREE.AxesHelper(0.4); axes.visible = false; scene.add(axes)
  resetView()
  ro = new ResizeObserver(resize); ro.observe(el); resize()
  const loop = () => { raf = requestAnimationFrame(loop); if (dirty) { dirty = false; renderer.render(scene, camera) } }; loop()
}
function resize() {
  const el = sceneEl.value; if (!el) return
  renderer.setSize(el.clientWidth, el.clientHeight); camera.aspect = el.clientWidth / Math.max(1, el.clientHeight); camera.updateProjectionMatrix(); redraw()
}
function resetView() { camera.position.set(-6, -6, 6); controls.target.set(0, 0, 0); controls.update(); redraw() }
function applyPointSize() { points.material.size = pointSize.value; redraw() }

function setColor(i, rgb, z) {
  if (heightColor.value) {
    const c = new THREE.Color().setHSL((1 - Math.max(0, Math.min(1, (z + 1) / 4))) * 0.66, 0.9, 0.55)
    colArr[3 * i] = c.r * 255; colArr[3 * i + 1] = c.g * 255; colArr[3 * i + 2] = c.b * 255
  } else {
    colArr[3 * i] = (rgb >> 16) & 255; colArr[3 * i + 1] = (rgb >> 8) & 255; colArr[3 * i + 2] = rgb & 255
  }
}
function appendPacked(buf, byteOffset, n) {   // n points of (f32 x, f32 y, f32 z, u32 rgb)
  const f = new Float32Array(buf, byteOffset, n * 4), u = new Uint32Array(buf, byteOffset, n * 4)
  const m = Math.min(n, MAXP - count), start = count
  for (let k = 0; k < m; k++) {
    const i = start + k; posArr[3 * i] = f[4 * k]; posArr[3 * i + 1] = f[4 * k + 1]; posArr[3 * i + 2] = f[4 * k + 2]
    setColor(i, u[4 * k + 3], f[4 * k + 2])
  }
  count += m; mapCount.value = count
  const g = points.geometry, pa = g.attributes.position, ca = g.attributes.color
  pa.updateRange = { offset: 3 * start, count: 3 * m }; ca.updateRange = { offset: 3 * start, count: 3 * m }
  pa.needsUpdate = true; ca.needsUpdate = true; g.setDrawRange(0, count); redraw()
}
function recolor() {
  // repaint all points (rgb is not kept separately: reload the map to get the true colors back)
  if (!heightColor.value) { reloadMap(true); return }
  for (let i = 0; i < count; i++) setColor(i, 0, posArr[3 * i + 2])
  const ca = points.geometry.attributes.color; ca.updateRange = { offset: 0, count: 3 * count }; ca.needsUpdate = true; redraw()
}
function clearMap() {
  count = 0; mapCount.value = 0; points.geometry.setDrawRange(0, 0)
  trajN = 0; trajLen.value = 0; lastT = null; traj.geometry.setDrawRange(0, 0); redraw()
}
const b64 = s => { const bin = atob(s); const a = new Uint8Array(bin.length); for (let i = 0; i < bin.length; i++) a[i] = bin.charCodeAt(i); return a.buffer }

async function reloadMap(keepTraj = false) {
  if (loadingMap.value) return
  loadingMap.value = true; queue = []
  try {
    const r = await fetch('/api/v1/fastlivo/map_full', { cache: 'no-store' })
    if (!r.ok) { session = st.value.map_session || null; return }
    const buf = await r.arrayBuffer(); const dv = new DataView(buf)
    const magic = new TextDecoder().decode(new Uint8Array(buf, 0, 7))
    if (magic !== 'SS1MAP1') throw new Error('bad map file')
    const sess = Number(dv.getBigInt64(8, true)), n = Number(dv.getBigInt64(16, true))
    if (keepTraj) { count = 0; points.geometry.setDrawRange(0, 0) } else clearMap()
    appendPacked(buf, 24, Math.min(n, (buf.byteLength - 24) / 16))
    session = sess
  } catch (e) {
    console.error(e); ElMessage.error('加载地图失败：' + e.message)
  } finally {
    loadingMap.value = false
    const q = queue; queue = []; q.forEach(onDelta)
  }
}
function onDelta(m) {
  if (loadingMap.value) { queue.push(m); return }
  if (!m || !m.data || !m.width) return
  appendPacked(b64(m.data), 0, m.width)
}
function onOdom(m) {
  const P = (m.pose || m._pose); const pp = P && (P.pose || P._pose); if (!pp) return
  const p = pp.position, q = pp.orientation
  pose.value = { x: p.x, y: p.y, z: p.z }
  axes.visible = true; axes.position.set(p.x, p.y, p.z); axes.quaternion.set(q.x, q.y, q.z, q.w); redraw()
  if (!lastT || (p.x - lastT[0]) ** 2 + (p.y - lastT[1]) ** 2 + (p.z - lastT[2]) ** 2 > 0.02 ** 2) {
    if (lastT) trajLen.value += Math.hypot(p.x - lastT[0], p.y - lastT[1], p.z - lastT[2])
    if (trajN < MAXT) {
      trajArr.set([p.x, p.y, p.z], 3 * trajN); trajN++
      const a = traj.geometry.attributes.position; a.updateRange = { offset: 3 * (trajN - 1), count: 3 }; a.needsUpdate = true
      traj.geometry.setDrawRange(0, trajN)
    }
    lastT = [p.x, p.y, p.z]
  }
  if (follow.value) {
    const d = new THREE.Vector3(p.x, p.y, p.z).sub(controls.target); controls.target.add(d); camera.position.add(d); controls.update()
  }
}
function onImage(m) { if (m && m.data) img.value = `data:image/${(m.format || 'jpeg').includes('png') ? 'png' : 'jpeg'};base64,${m.data}` }

// ------------------------------------------------------------------ ROS topics + REST
const subs = [['/map_delta', 'sensor_msgs/msg/PointCloud2', onDelta], ['/aft_mapped_to_init', 'nav_msgs/msg/Odometry', onOdom],
  ['/rgb_img/jpeg', 'sensor_msgs/msg/CompressedImage', onImage]]
function subscribeAll() { subs.forEach(([t, ty, cb]) => conn.subscribeTopic(t, ty, cb)) }
watch(() => conn.isConnected, c => { if (c) { subscribeAll(); reloadMap(true) } })

let poll, clock
async function refresh() {
  try {
    const s = await api('/status'); const prevPhase = st.value.phase; st.value = s
    if (s.now) clockOffset.value = s.now - Date.now() / 1000
    if (s.map_session && session !== null && s.map_session !== session) reloadMap(false)    // FAST-LIVO2 restarted: new map
    if (prevPhase === 'stopping' && s.phase === 'idle') { if (s.message) ElMessage.success(s.message); loadMaps() }
  } catch (e) { /* backend restarting */ }
}
async function start(force) {
  starting.value = true
  try {
    await api('/start', { method: 'POST', headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ ...opts, record_max_s: recMin.value * 60, force }) })
    ElMessage.success('FAST-LIVO2 已启动'); img.value = ''
  } catch (e) { ElMessage.error(e.message) } finally { starting.value = false; refresh() }
}
async function stop() {
  try { await api('/stop', { method: 'POST' }); ElMessage.info('正在停止' + (opts.save_map ? '并保存地图（约 10–60 秒）' : '')) } catch (e) { ElMessage.error(e.message) }
  refresh()
}
async function recordStart() {
  try { await api('/record/start', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ max_s: recMin.value * 60 }) }) } catch (e) { ElMessage.error(e.message) }
  refresh()
}
async function recordStop() {
  recStopping.value = true
  try { const r = await api('/record/stop', { method: 'POST' }); ElMessage.success('录包已停止 ' + (r.message || '')) } catch (e) { ElMessage.error(e.message) } finally { recStopping.value = false; refresh() }
}
async function restartDriver() {
  restarting.value = true
  try { const r = await api('/driver/restart', { method: 'POST' }); ElMessage[r.hostid.ok ? 'success' : 'warning']('驱动已重启，DDS 主机 ID ' + (r.hostid.ok ? '一致' : '仍不一致')) } catch (e) { ElMessage.error(e.message) } finally { restarting.value = false; refresh() }
}
async function loadMaps() { try { maps.value = await api('/maps') } catch (e) { /* ignore */ } }

onMounted(async () => {
  initScene()
  if (conn.isConnected) subscribeAll()
  await refresh(); await reloadMap(false); loadMaps()
  poll = setInterval(refresh, 1000); clock = setInterval(() => { now.value = Date.now() / 1000 }, 1000)
})
onBeforeUnmount(() => {
  clearInterval(poll); clearInterval(clock); cancelAnimationFrame(raf); ro && ro.disconnect()
  subs.forEach(([t, , cb]) => conn.unsubscribeTopic(t, cb))
  controls && controls.dispose(); renderer && renderer.dispose()
})
</script>

<style scoped>
.livo { display: flex; height: 100%; }
.scene { flex: 1; position: relative; min-width: 0; }
.overlay { position: absolute; left: 10px; top: 8px; color: #cfd8e3; font: 12px/1.6 ui-monospace, monospace; background: rgba(0,0,0,.45); padding: 4px 8px; border-radius: 4px; pointer-events: none; }
.view-tools { position: absolute; left: 10px; bottom: 8px; display: flex; align-items: center; gap: 10px; background: rgba(0,0,0,.45); padding: 4px 10px; border-radius: 4px; color: #cfd8e3; }
.side { width: 380px; overflow-y: auto; padding: 8px; background: #11151c; color: #d5dde8; }
.card { margin-bottom: 8px; }
.row { display: flex; align-items: center; gap: 8px; margin-bottom: 8px; flex-wrap: wrap; }
.lbl { font-size: 12px; color: #9aa6b5; }
.msg { font-size: 12px; color: #5fd38d; margin-top: 4px; }
.warn { font-size: 12px; color: #ffcf70; background: #3a2c10; padding: 6px; border-radius: 4px; margin-top: 6px; }
.kv { width: 100%; font-size: 12px; border-collapse: collapse; }
.kv td { padding: 2px 4px; border-bottom: 1px solid #2a313c; color: #d5dde8; }
.kv td:first-child { color: #9aa6b5; width: 46%; }
.bad { color: #ff6b6b !important; font-weight: 600; }
.small { font-size: 12px; }
.muted { color: #8792a2; }
.cam { width: 100%; border-radius: 4px; display: block; }
.map-row { margin-bottom: 6px; }
.dl { display: inline-block; font-size: 12px; margin-right: 8px; color: #6cb8ff; }
.rviz-link { float: right; font-size: 12px; color: #6cb8ff; }
</style>
