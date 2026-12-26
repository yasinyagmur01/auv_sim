// uwsim görsel ikizi. Yalnızca kayıtlı koşuyu gösterir, fizik hesaplamaz.
import * as THREE from 'three'
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js'

const $ = (id) => document.getElementById(id)
const RUNS = JSON.parse($('veri').textContent)
// Su görüşü (m); son adım sönümü kapatır. Yalnızca görüntüyü etkiler.
const GORUS = [0.5, 1, 2, 4, 8, 15, 30, 60, Infinity]
const FAZ = {
  hazirlik: 'Hazırlık', dalis_1: 'Dalış', seyir_1: 'Kare 1’e seyir', kare_1: 'Kare 1’de arama',
  yuzey_1: 'Kare 1’de yüzey', dalis_2: 'Dalış', seyir_2: 'Kare 2’ye seyir', kare_2: 'Kare 2’de arama',
  yuzey_2: 'Kare 2’de yüzey', donus: 'Dönüş', varis_yuzeyi: 'Varış', iptal: 'İptal',
  konum_3: 'GPS ile düzeltme', yaklasma_3: 'Varışa yaklaşma',
  konum_1: 'GPS ile düzeltme', yaklasma_1: 'Kare 1’e yaklaşma',
}
const RENK = { gercek: 0xf4fffb, tahmin: 0xff6a3d, su: 0x0a3a3d }
const SU_FOV = 75.8 // ZED 2i yatay görüş açısı, suda (docs/VALIDATION_FAZ2_EK.md §1)

const renderer = new THREE.WebGLRenderer({ antialias: true })
renderer.setPixelRatio(Math.min(devicePixelRatio, 2))
document.body.prepend(renderer.domElement)
const scene = new THREE.Scene()
scene.background = new THREE.Color(RENK.su)
const camera = new THREE.PerspectiveCamera(50, 1, 0.05, 600)
const orbit = new OrbitControls(camera, renderer.domElement)
orbit.maxDistance = 260
scene.add(new THREE.HemisphereLight(0xd9fff4, 0x3d5a4c, 2.2))
const gunes = new THREE.DirectionalLight(0xffffff, 1.6)
gunes.position.set(40, 90, 20)
scene.add(gunes)

// Bütün saha NED'de kurulur; dönüşüm tek yerde: Kuzey -> -Z, Doğu -> X, Aşağı -> -Y.
const ned = new THREE.Group()
ned.quaternion.setFromRotationMatrix(new THREE.Matrix4().makeBasis(
  new THREE.Vector3(0, 0, -1), new THREE.Vector3(1, 0, 0), new THREE.Vector3(0, -1, 0)))
ned.updateMatrixWorld()
scene.add(ned)
const world = (p) => new THREE.Vector3(p[0], p[1], p[2]).applyMatrix4(ned.matrixWorld)

const mat = (color, extra = {}) => new THREE.MeshStandardMaterial({ color, roughness: 0.75, ...extra })
const line = (points, color, extra = {}) => new THREE.Line(
  new THREE.BufferGeometry().setFromPoints(points.map((p) => new THREE.Vector3(...p))),
  new THREE.LineBasicMaterial({ color, ...extra }))
const mesh = (geometry, material, [x, y, z] = [0, 0, 0]) => {
  const m = new THREE.Mesh(geometry, material)
  m.position.set(x, y, z)
  return m
}

let run, field, arac, hayalet, izGercek, izTahmin, hataCizgi
let now = 0, playing = false, mode = 'serbest', labels = []

function label(text, at) {
  const el = document.createElement('div')
  el.className = 'etiket'
  el.textContent = text
  document.body.append(el)
  labels.push({ el, at })
}

function buildField() {
  const f = run.field, g = new THREE.Group()
  const [x0, x1, y0, y1] = f.bounds, cx = (x0 + x1) / 2, cy = (y0 + y1) / 2
  // Zemin düzdür (saha dosyası); ton farkı yalnızca mesafe duygusu verir.
  const floor = new THREE.PlaneGeometry(1200, 1200, 200, 200)
  const color = new Float32Array(floor.attributes.position.count * 3)
  for (let i = 0; i < color.length / 3; i++) {
    const x = floor.attributes.position.getX(i), y = floor.attributes.position.getY(i)
    const n = 0.5 + 0.25 * Math.sin(x * 0.31 + Math.sin(y * 0.17) * 2) + 0.25 * Math.sin(y * 0.43 + x * 0.11)
    color.set([0.27 + 0.1 * n, 0.33 + 0.09 * n, 0.25 + 0.07 * n], i * 3)
  }
  floor.setAttribute('color', new THREE.BufferAttribute(color, 3))
  const dip = mesh(floor, mat(0xffffff, { vertexColors: true, side: THREE.DoubleSide }), [cx, cy, f.bottom])
  dip.rotation.x = Math.PI
  g.add(dip)
  for (let x = Math.ceil(x0 / 10) * 10; x <= x1; x += 10) g.add(line([[x, y0, f.bottom - 0.03], [x, y1, f.bottom - 0.03]], 0x6f8f7c, { transparent: true, opacity: 0.35 }))
  for (let y = Math.ceil(y0 / 10) * 10; y <= y1; y += 10) g.add(line([[x0, y, f.bottom - 0.03], [x1, y, f.bottom - 0.03]], 0x6f8f7c, { transparent: true, opacity: 0.35 }))
  g.add(mesh(new THREE.PlaneGeometry(1200, 1200), new THREE.MeshBasicMaterial({ color: 0x7fd0c4, transparent: true, opacity: 0.13, side: THREE.DoubleSide, depthWrite: false }), [cx, cy, 0]))
  g.add(line([[x0, y0, 0], [x1, y0, 0], [x1, y1, 0], [x0, y1, 0], [x0, y0, 0]], 0xa3c4c0, { transparent: true, opacity: 0.5 }))
  for (const s of f.squares) {
    const c = s.corners
    g.add(line([...c, c[0]].map(([x, y]) => [x, y, 0]), RENK.tahmin))
    g.add(line([...c, c[0]].map(([x, y]) => [x, y, f.bottom - 0.05]), RENK.tahmin))
    for (const [x, y] of c) {
      g.add(mesh(new THREE.SphereGeometry(0.28, 20, 14), mat(RENK.tahmin), [x, y, -0.08]))
      g.add(line([[x, y, 0], [x, y, f.bottom]], 0xffb59c, { transparent: true, opacity: 0.45 }))
    }
    label(s.name.replace('kare', 'Kare '), [...s.center, -1.2])
    if (s.name === f.object_square) {
      const o = mesh(new THREE.CylinderGeometry(0.15, 0.15, 0.3, 24), mat(0xffe14d), [...s.center, f.bottom - 0.15])
      o.rotation.x = Math.PI / 2
      g.add(o)
      label('Obje (kura; şekli açıklanmadı)', [...s.center, f.bottom - 0.6])
    }
  }
  const ring = Array.from({ length: 65 }, (_, i) => [f.arrival[0] + f.arrival_radius * Math.cos(i * Math.PI / 32), f.arrival[1] + f.arrival_radius * Math.sin(i * Math.PI / 32), 0])
  g.add(line(ring, 0x8fe3b0))
  label(`Varış (${f.arrival_radius} m)`, [...f.arrival, -1.2])
  return g
}

function buildVehicle(ghost) {
  const g = new THREE.Group()
  const m = (color) => ghost
    ? new THREE.MeshBasicMaterial({ color: RENK.tahmin, transparent: true, opacity: 0.32, depthWrite: false })
    : mat(color, { roughness: 0.45 })
  // Gövde temsilîdir: gerçek CAD mekanik ekibinden gelince değişecek.
  // İticilerin yeri ve yönü araç dosyasından okunur.
  const span = run.thrusters.reduce((a, u) => [Math.max(a[0], Math.abs(u.p[0])), Math.max(a[1], Math.abs(u.p[1]))], [0.15, 0.1])
  const tube = mesh(new THREE.CapsuleGeometry(0.075, span[0] * 1.7, 8, 24), m(0xe9eef0))
  tube.rotation.z = Math.PI / 2
  g.add(tube)
  const nose = mesh(new THREE.SphereGeometry(0.066, 24, 16), m(0x14282b), [span[0] * 0.85 + 0.022, 0, 0])
  g.add(nose)
  for (const side of [-1, 1]) g.add(mesh(new THREE.BoxGeometry(span[0] * 2.3, 0.014, 0.2), m(0xffc629), [0, side * span[1] * 0.72, 0.02]))
  for (const x of [-0.5, 0.5]) g.add(mesh(new THREE.BoxGeometry(0.03, span[1] * 1.44, 0.02), m(0x3b4a4d), [x * span[0], 0, -0.06]))
  g.jets = run.thrusters.map((u) => {
    const pod = new THREE.Group()
    pod.position.set(...u.p)
    pod.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), new THREE.Vector3(...u.d).normalize())
    const duct = mesh(new THREE.CylinderGeometry(0.048, 0.048, 0.05, 24, 1, true), m(0x1c2f33))
    duct.material.side = THREE.DoubleSide
    pod.add(duct, mesh(new THREE.CylinderGeometry(0.018, 0.018, 0.075, 12), m(0x1c2f33)))
    const jet = mesh(new THREE.ConeGeometry(0.034, 1, 16, 1, true), new THREE.MeshBasicMaterial({ color: 0xbdf5ff, transparent: true, opacity: 0.55, depthWrite: false }))
    if (!ghost) pod.add(jet)
    g.add(pod)
    return jet
  })
  return g
}

function trail(rows, color) {
  const points = rows.map((p) => new THREE.Vector3(...(p[0] === null ? [0, 0, 0] : p)))
  const l = new THREE.Line(new THREE.BufferGeometry().setFromPoints(points), new THREE.LineBasicMaterial({ color }))
  l.frustumCulled = false
  return l
}

function load(index) {
  run = RUNS[index]
  labels.forEach((l) => l.el.remove())
  labels = []
  ned.clear()
  field = buildField()
  arac = buildVehicle(false)
  hayalet = buildVehicle(true)
  izGercek = trail(run.p, RENK.gercek)
  izTahmin = trail(run.nav, RENK.tahmin)
  hataCizgi = line([[0, 0, 0], [0, 0, 0]], RENK.tahmin)
  hataCizgi.frustumCulled = false
  ned.add(field, arac, hayalet, izGercek, izTahmin, hataCizgi)

  const end = run.t.at(-1), strip = $('fazlar')
  $('zaman').max = end
  strip.replaceChildren()
  const marks = [{ t: 0, to: run.phases[0] }, ...run.events]
  marks.forEach((e, i) => {
    const el = document.createElement('i')
    el.style.width = `${100 * ((marks[i + 1]?.t ?? end) - e.t) / end}%`
    el.className = e.to.startsWith('kare') ? 'kare' : /yuzey|konum|hazirlik/.test(e.to) ? 'yuzey' : e.to === 'iptal' ? 'iptal' : ''
    el.title = FAZ[e.to] ?? e.to
    strip.append(el)
  })
  $('puan').replaceChildren(...run.score.items.map((item) => {
    const li = document.createElement('li'), b = document.createElement('b')
    b.textContent = item.points
    li.append(b, item.text[0].toLocaleUpperCase('tr') + item.text.slice(1))
    return li
  }))
  now = Math.min(now, end)
  arac.position.set(...sample().p) // takip kamerası aracın önceki yerine göre kayar
  viewpoint()
  draw()
}

function viewpoint() {
  const [x0, x1, y0, y1] = run.field.bounds, c = world([(x0 + x1) / 2 - 8, (y0 + y1) / 2, run.field.bottom / 2])
  orbit.enabled = mode !== 'arac'
  orbit.enableRotate = mode !== 'ustten'
  camera.up.set(0, 1, 0)
  if (mode === 'serbest') {
    orbit.target.copy(c)
    camera.position.copy(world([-22, 58, -34]))
  } else if (mode === 'ustten') {
    orbit.target.copy(c)
    camera.position.copy(c).add(new THREE.Vector3(0, 140, 0.01))
  } else if (mode === 'takip') {
    const s = sample()
    orbit.target.copy(world(s.p))
    camera.position.copy(world([s.p[0] - 2.2, s.p[1] + 1.5, s.p[2] - 0.9]))
  }
  $('egimKutu').hidden = mode !== 'arac'
  document.querySelectorAll('[data-kamera]').forEach((b) => b.setAttribute('aria-pressed', b.dataset.kamera === mode))
}

const qa = new THREE.Quaternion(), qb = new THREE.Quaternion()
function sample() {
  const t = run.t
  let lo = 0, hi = t.length - 1
  while (hi - lo > 1) { const m = (lo + hi) >> 1; if (t[m] <= now) lo = m; else hi = m }
  const a = Math.min(1, Math.max(0, (now - t[lo]) / (t[hi] - t[lo] || 1)))
  const mix = (rows) => rows[lo][0] === null ? null : rows[lo].map((v, i) => v + a * (rows[hi][i] - v))
  const [w, x, y, z] = run.q[lo], [w2, x2, y2, z2] = run.q[hi]
  qa.set(x, y, z, w).slerp(qb.set(x2, y2, z2, w2), a)
  return { i: a < 1 ? lo : hi, p: mix(run.p), q: qa, nav: mix(run.nav), v: run.v[lo] + a * (run.v[hi] - run.v[lo]), f: mix(run.thrust) }
}

const say = (v, unit, digits = 2) => `${v.toFixed(digits).replace('.', ',')} ${unit}`
const clock = (s) => `${Math.floor(s / 60)}:${String(Math.floor(s % 60)).padStart(2, '0')}`

function cut(l, i, p) {
  // Yol o ana kadar çizilir; son nokta aracın kendisidir, iz aracın önüne geçmez.
  const pos = l.geometry.attributes.position, k = Math.min(i + 1, pos.count - 1)
  if (l.userData.k !== undefined) pos.setXYZ(l.userData.k, ...l.userData.old)
  l.userData = { k, old: [pos.getX(k), pos.getY(k), pos.getZ(k)] }
  pos.setXYZ(k, ...p)
  pos.needsUpdate = true
  l.geometry.setDrawRange(0, k + 1)
}

function draw() {
  const s = sample(), showNav = $('tahmin').getAttribute('aria-pressed') === 'true' && s.nav !== null
  const before = arac.getWorldPosition(new THREE.Vector3())
  arac.position.set(...s.p)
  arac.quaternion.copy(s.q)
  const here = world(s.p)
  if (mode === 'takip') {
    camera.position.add(here).sub(before)
    orbit.target.copy(here)
  }
  if (mode === 'arac') {
    // Eğim dikeyden öne ölçülür: 0 tam aşağı, 90 tam ileri.
    const e = THREE.MathUtils.degToRad(+$('egim').value)
    const dir = new THREE.Vector3(Math.sin(e), 0, Math.cos(e)), up = new THREE.Vector3(Math.cos(e), 0, -Math.sin(e))
    const nose = new THREE.Vector3(0.32, 0, 0.1).applyQuaternion(s.q).add(arac.position)
    camera.position.copy(nose).applyMatrix4(ned.matrixWorld)
    camera.up.copy(up.applyQuaternion(s.q).applyQuaternion(ned.quaternion))
    camera.lookAt(dir.applyQuaternion(s.q).add(nose).applyMatrix4(ned.matrixWorld))
  } else orbit.update()
  camera.fov = mode === 'arac' ? THREE.MathUtils.radToDeg(2 * Math.atan(Math.tan(THREE.MathUtils.degToRad(SU_FOV / 2)) / camera.aspect)) : 50
  camera.updateProjectionMatrix()
  camera.updateMatrixWorld()

  // Araç ~0,5 m; uzaktan görünsün diye büyütülür ve ekranda söylenir.
  const scale = mode === 'arac' ? 1 : Math.min(14, Math.max(1, camera.position.distanceTo(here) / 11))
  arac.scale.setScalar(scale)
  arac.jets.forEach((jet, k) => {
    const f = s.f?.[k] ?? 0, length = Math.abs(f) * 0.012
    jet.visible = length > 0.01
    jet.scale.set(1, Math.max(length, 0.01), 1)
    jet.position.y = -Math.sign(f) * (0.03 + length / 2)
    jet.rotation.x = f > 0 ? Math.PI : 0
  })
  hayalet.visible = izTahmin.visible = hataCizgi.visible = showNav
  cut(izGercek, s.i, s.p)
  if (s.nav) {
    hayalet.position.set(...s.nav)
    hayalet.quaternion.copy(s.q)
    hayalet.scale.setScalar(scale)
    cut(izTahmin, s.i, s.nav)
    hataCizgi.geometry.setFromPoints([arac.position, hayalet.position])
  }

  const gorus = GORUS[+$('gorus').value], suda = camera.position.y < 0
  scene.fog = Number.isFinite(gorus) && suda ? new THREE.FogExp2(RENK.su, 2 / gorus) : new THREE.Fog(RENK.su, 110, 420)

  const phase = run.phases[run.phase[s.i]], done = now >= run.t.at(-1) - 0.05
  $('faz').textContent = FAZ[phase] ?? phase
  $('derinlik').textContent = say(Math.max(0, s.p[2]), 'm')
  $('irtifa').textContent = say(run.field.bottom - s.p[2], 'm')
  $('hiz').textContent = say(s.v, 'm/s')
  $('hata').textContent = s.nav ? say(Math.hypot(s.p[0] - s.nav[0], s.p[1] - s.nav[1]), 'm') : '-'
  $('saat').textContent = `${clock(now)}  ${done ? `${run.score.gp} puan` : ''}`
  $('zaman').value = now
  $('gorusYazi').textContent = Number.isFinite(gorus) ? say(gorus, 'm', gorus < 1 ? 1 : 0) : 'sınırsız'
  $('egimYazi').textContent = `${$('egim').value}° öne`
  const not = [
    scale > 1.05 ? `Araç ${scale.toFixed(0)} kat büyük çiziliyor.` : '',
    Number.isFinite(gorus) && !suda ? 'Kamera su üstünde: görüş ayarı etkisiz.' : '',
    done && run.score.abort ? `Görev iptal: ${run.score.abort}` : '',
  ].filter(Boolean).join(' ')
  $('not').textContent = not
  $('not').hidden = !not
  run.score.items.forEach((item, k) => {
    const got = item.ok && now >= (item.t ?? run.t.at(-1) - 0.05)
    $('puan').children[k].className = got ? 'var' : done ? 'yok' : ''
  })
  for (const { el, at } of labels) {
    const v = world(at).project(camera)
    el.hidden = v.z > 1 || mode === 'arac' || Math.abs(v.x) > 1 || Math.abs(v.y) > 1
    el.style.transform = `translate(${(v.x + 1) / 2 * innerWidth}px,${(1 - v.y) / 2 * innerHeight}px) translate(-50%,-50%)`
  }
  renderer.render(scene, camera)
}

function resize() {
  camera.aspect = innerWidth / innerHeight
  renderer.setSize(innerWidth, innerHeight)
  if (run) draw()
}

function play(on) {
  if (on && now >= run.t.at(-1) - 0.05) now = 0
  playing = on
  $('oynat').textContent = on ? 'Durdur' : 'Oynat'
}

const seek = (t) => { now = Math.min(run.t.at(-1), Math.max(0, t)); draw() }
RUNS.forEach((r, i) => $('kosu').add(new Option(`${r.label} (${r.score.gp} puan)`, i)))
$('kosu').onchange = (e) => load(+e.target.value)
$('oynat').onclick = () => play(!playing)
$('zaman').oninput = (e) => seek(+e.target.value)
$('gorus').oninput = $('egim').oninput = draw
$('tahmin').onclick = (e) => { e.target.setAttribute('aria-pressed', e.target.getAttribute('aria-pressed') !== 'true'); draw() }
document.querySelectorAll('[data-kamera]').forEach((b) => { b.onclick = () => { mode = b.dataset.kamera; viewpoint(); draw() } })
addEventListener('keydown', (e) => {
  if (/SELECT|INPUT/.test(e.target.tagName)) return
  if (e.code === 'Space' && e.target.tagName !== 'BUTTON') { e.preventDefault(); play(!playing) }
  if (e.code === 'ArrowRight') seek(now + 5)
  if (e.code === 'ArrowLeft') seek(now - 5)
})
addEventListener('resize', resize)

resize()
load(0)
let last = performance.now()
renderer.setAnimationLoop((t) => {
  if (playing) {
    now += Math.min(0.1, (t - last) / 1000) * +$('carpan').value
    if (now >= run.t.at(-1)) { now = run.t.at(-1); play(false) }
  }
  last = t
  draw()
})
