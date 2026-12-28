import assert from 'node:assert/strict'
import test from 'node:test'
import { effectScope } from 'vue'
import { createPinia, setActivePinia } from 'pinia'
import { useRosClient } from '../src/composables/useRosClient.js'
import { useConnectionStore } from '../src/composables/useConnectionStore.js'

const flush = async () => { for (let i = 0; i < 12; i++) await Promise.resolve() }

const harness = async run => {
  const names = ['WebSocket', 'setTimeout', 'clearTimeout', 'setInterval', 'clearInterval']
  const originals = Object.fromEntries(names.map(name => [name, globalThis[name]]))
  const sockets = [], timers = new Map()
  let next = 0
  class Socket {
    static OPEN = 1
    constructor() { this.readyState = 0; this.sent = []; this.closed = false; sockets.push(this) }
    send(text) { this.sent.push(JSON.parse(text)) }
    close() { this.closed = true; this.readyState = 3 }
    receive(value) { this.onmessage?.({ data: JSON.stringify(value) }) }
    ready(codec) {
      this.readyState = 1
      this.receive({ version: 2, event: 'hello', capabilities: { protocol_version: 2, read_only: false,
        pointcloud_codec: codec, publish_types: ['geometry_msgs/msg/PoseStamped'] } })
      if (this.last('ping')) this.reply(this.last('ping'), { pong: true })
    }
    last(method) { return this.sent.filter(item => item.method === method).at(-1) }
    reply(request, result = {}) { this.receive({ version: 2, id: request.id, ok: true, result }) }
  }
  globalThis.WebSocket = Socket
  globalThis.setTimeout = (callback, delay) => { const id = ++next; timers.set(id, { callback, delay }); return id }
  globalThis.clearTimeout = id => timers.delete(id)
  globalThis.setInterval = () => ++next
  globalThis.clearInterval = () => {}
  const timer = delay => {
    const found = [...timers].find(([, value]) => value.delay === delay)
    assert.ok(found, `Missing ${delay}ms timer`)
    timers.delete(found[0]); found[1].callback()
  }
  setActivePinia(createPinia())
  const store = useConnectionStore()
  store.reconnectInterval = 25
  try { await run({ store, sockets, timers, timer }) }
  finally { store.disconnect(); await flush(); for (const name of names) globalThis[name] = originals[name] }
}

test('panels share in-flight discovery but refresh and reconnect start new lookups', () => harness(async ({ store, sockets, timer }) => {
  await store.connect()
  const first = sockets[0]
  first.ready()
  const panels = [store.getTopics(), store.getTopics()]
  assert.equal(first.sent.filter(request => request.method === 'topics.list').length, 1)
  const topics = [{ name: '/mavros/state', message_type: 'mavros_msgs/msg/State' }]
  first.reply(first.last('topics.list'), { topics })
  assert.deepEqual(await Promise.all(panels), [topics, topics])
  const pending = store.getTopics()
  assert.equal(first.sent.filter(request => request.method === 'topics.list').length, 2)
  first.onclose({ code: 1006 })
  timer(25)
  const second = sockets[1]
  second.ready()
  const next = store.getTopics()
  assert.deepEqual(await pending, [])
  const joined = store.getTopics()
  assert.equal(second.sent.filter(request => request.method === 'topics.list').length, 1)
  second.reply(second.last('topics.list'), { topics: [{ name: '/new' }] })
  assert.deepEqual(await next, [{ name: '/new' }])
  assert.deepEqual(await joined, await next)
}))

test('cloud subscriptions share a lazy channel, release it on last ACK and never carry commands', () => harness(async ({ store, sockets }) => {
  const codec = 'shuffle-lz4-v1'
  const type = 'sensor_msgs/msg/PointCloud2'
  const seen = []
  const listener = msg => seen.push(msg.n)
  await store.connect()
  const [main] = sockets
  main.ready(codec)
  store.subscribeTopic('/pose', 'nav_msgs/msg/Odometry', listener)
  main.reply(main.last('topics.subscribe'))
  await flush()
  assert.equal(sockets.length, 1)
  store.subscribeTopic('/points', type, listener, { incremental: true })
  store.subscribeTopic('/map', type, listener)
  assert.equal(sockets.length, 2)
  const lane = sockets[1]
  lane.ready(codec)
  await flush()
  assert.equal(lane.sent.length, 2)
  for (const req of lane.sent) {
    assert.equal(req.params.pointcloud_codec, codec)
    assert.equal(!!req.params.incremental, req.params.topic === '/points')
    lane.reply(req)
  }
  await flush()
  const publish = (topic, n) => lane.receive({ version: 2, event: 'topic.message', topic, msg: { n } })
  publish('/points', 1)
  publish('/pose', 2)
  assert.deepEqual(seen, [1])
  store.unsubscribeTopic('/map', listener)
  await flush()
  lane.reply(lane.last('topics.unsubscribe'))
  await flush()
  assert.equal(lane.closed, false)
  store.unsubscribeTopic('/points', listener)
  await flush()
  lane.reply(lane.last('topics.unsubscribe'))
  await flush()
  assert.equal(lane.closed, true)
  assert.equal(main.closed, false)
  assert.deepEqual(store.subscribedTopics, ['/pose'])
}))

test('cloud channel loss falls back only cloud handlers and ignores late ACKs and messages', () => harness(async ({ store, sockets }) => {
  const codec = 'compact-v1'
  await store.connect()
  const [main] = sockets
  main.ready(codec)
  const seen = []
  const listener = msg => seen.push(msg.n)
  store.subscribeTopic('/pc', 'sensor_msgs/msg/PointCloud2', listener, { incremental: true })
  const lane = sockets[1]
  lane.ready(codec)
  await flush()
  const late = lane.onmessage
  const first = lane.last('topics.subscribe')
  lane.onclose({ code: 1006 })
  await flush()
  assert.ok(store.isConnected)
  const req = main.last('topics.subscribe')
  assert.equal(req.params.incremental, true)
  assert.equal(req.params.pointcloud_codec, codec)
  main.reply(req)
  await flush()
  late({ data: JSON.stringify({ version: 2, id: first.id, ok: true }) })
  const msg = { version: 2, event: 'topic.message', topic: '/pc', msg: { n: 5 } }
  late({ data: JSON.stringify(msg) })
  main.receive(msg)
  assert.deepEqual(seen, [5])
  assert.equal(sockets.length, 2)
  assert.equal(main.sent.filter(x => x.method === 'topics.subscribe').length, 1)
  assert.deepEqual(store.subscribedTopics, ['/pc'])
}))

test('a stalled secondary handshake cannot stall odometry or replay a cancelled display', () => harness(async ({ store, sockets, timer }) => {
  await store.connect()
  const [main] = sockets
  const codec = 'shuffle-lz4-v1'
  main.ready(codec)
  const seen = []
  const collect = msg => seen.push(msg.n)
  store.subscribeTopic('/pc', 'sensor_msgs/msg/PointCloud2', collect)
  store.subscribeTopic('/gone', 'sensor_msgs/msg/PointCloud2', collect)
  store.unsubscribeTopic('/gone', collect)
  store.subscribeTopic('/odom', 'nav_msgs/msg/Odometry', collect)
  const command = main.last('topics.subscribe')
  assert.equal(command.params.topic, '/odom')
  assert.equal(command.params.pointcloud_codec, undefined)
  main.reply(command)
  await flush()
  main.receive({ version: 2, event: 'topic.message', topic: '/odom', msg: { n: 7 } })
  assert.deepEqual(seen, [7])
  timer(5000)
  await flush()
  assert.equal(sockets[1].closed, true)
  assert.deepEqual(main.sent.filter(m => m.method === 'topics.subscribe').map(m => m.params.topic), ['/odom', '/pc'])
  const request = main.last('topics.subscribe')
  assert.equal(request.params.pointcloud_codec, codec)
  main.reply(request)
  await flush()
  assert.deepEqual(store.subscribedTopics, ['/odom', '/pc'])
  await store.reconnect()
  sockets[2].ready(codec)
  sockets[3].ready(codec)
  await flush()
  assert.equal(sockets[3].last('topics.subscribe').params.topic, '/pc')
  assert.equal(sockets[2].last('topics.subscribe').params.topic, '/odom')
  store.disconnect()
  assert.ok(sockets.every(socket => socket.closed))
}))

test('a display registered before hello survives reconnect; removed displays do not replay', () => harness(async ({ store, sockets }) => {
  const scope = effectScope()
  const client = scope.run(useRosClient)
  const received = []
  const type = 'nav_msgs/msg/Odometry'
  const subscription = client.subscribe('/odom', type, msg => received.push(msg.n))
  assert.ok(subscription)
  const removed = client.subscribe('/removed', type, () => {})
  client.unsubscribe(removed)
  await client.initializeConnection()
  assert.equal(sockets[0].sent.length, 0)
  for (let i = 0; i < 2; i++) {
    if (i) await store.reconnect()
    const socket = sockets[i]
    socket.ready()
    await flush()
    const subscriptions = socket.sent.filter(m => m.method === 'topics.subscribe')
    assert.deepEqual(subscriptions.map(s => s.params.topic), ['/odom'])
    socket.reply(subscriptions[0])
    await flush()
    socket.receive({ version: 2, event: 'topic.message', topic: '/odom', msg: { n: i } })
  }
  assert.deepEqual(received, [0, 1])
  scope.stop()
  assert.equal(sockets[1].last('topics.unsubscribe').params.topic, '/odom')
}))

test('recovers desired subscriptions but never republishes a command after lost acknowledgement', () => harness(async ({ store, sockets, timer }) => {
  await store.connect(); const first = sockets[0]; first.ready(); await flush()
  const seen = []
  store.subscribeTopic('/points', 'sensor_msgs/msg/PointCloud2', message => seen.push(message), { reliability: 'reliable' })
  first.reply(first.last('topics.subscribe')); await flush()
  const pending = store.publishMessage('/goal_pose', 'geometry_msgs/msg/PoseStamped', { pose: {} }).catch(error => error)
  const command = first.last('topics.publish')
  const lateMessage = first.onmessage
  first.onclose({ code: 1006 }); await flush()
  assert.equal((await pending).code, 'submission_unknown')
  timer(25); const second = sockets[1]; second.ready(); await flush()
  assert.equal(second.last('topics.subscribe').params.reliability, 'reliable')
  assert.equal(second.sent.filter(m => ['topics.publish', 'topics.advertise'].includes(m.method)).length, 0)
  lateMessage({ data: JSON.stringify({ version: 2, id: command.id, ok: true, result: { status: 'submitted' } }) })
  second.reply(second.last('topics.subscribe')); await flush()
  second.receive({ version: 2, event: 'topic.message', topic: '/points', msg: { frame: 2 } })
  assert.deepEqual(seen, [{ frame: 2 }])
  assert.deepEqual(store.subscribedTopics, ['/points'])
}))

test('unsubscribe during subscribe and resubscribe during unsubscribe converge without leaking a topic', () => harness(async ({ store, sockets }) => {
  await store.connect(); const socket = sockets[0]; socket.ready(); await flush()
  const handler = () => {}
  store.subscribeTopic('/a', 'std_msgs/msg/Float64', handler)
  store.unsubscribeTopic('/a', handler)
  socket.reply(socket.last('topics.subscribe')); await flush()
  const unsubscribe = socket.last('topics.unsubscribe'); assert.ok(unsubscribe)
  store.subscribeTopic('/a', 'std_msgs/msg/Float64', handler)
  socket.reply(unsubscribe); await flush()
  assert.equal(socket.sent.filter(m => m.method === 'topics.subscribe').length, 2)
  socket.reply(socket.last('topics.subscribe')); await flush()
  assert.deepEqual(store.subscribedTopics, ['/a'])
  store.unsubscribeTopic('/a', handler)
  socket.reply(socket.last('topics.unsubscribe')); await flush()
  assert.deepEqual(store.subscribedTopics, [])
}))

test('each scope releases all its handles without removing a shared display', () => harness(async ({ store, sockets }) => {
  const first = effectScope(), second = effectScope()
  const scene = first.run(useRosClient), chart = second.run(useRosClient)
  const seen = []
  const track = msg => seen.push(msg.n)
  const type = 'nav_msgs/msg/Odometry'
  scene.subscribe('/odom', type, track)
  const extra = scene.subscribe('/odom', type, () => seen.push('extra'))
  chart.subscribe('/odom', type, track)
  await store.connect(); const socket = sockets[0]; socket.ready(); await flush()
  socket.reply(socket.last('topics.subscribe')); await flush()
  const emit = n => socket.receive({ version: 2, event: 'topic.message', topic: '/odom', msg: { n } })
  emit(1)
  assert.ok(scene.unsubscribe({ ...extra }))
  assert.equal(scene.unsubscribe(extra), false)
  emit(2)
  first.stop()
  emit(3)
  assert.deepEqual(seen, [1, 'extra', 1, 2, 2, 3])
  assert.equal(socket.last('topics.unsubscribe'), undefined)
  second.stop()
  assert.equal(socket.last('topics.unsubscribe').params.topic, '/odom')
  assert.equal(socket.sent.filter(m => m.method === 'topics.subscribe').length, 1)
}))

test('accept early snapshots, discard in-flight frames from the previous subscription', () => harness(async ({ store, sockets }) => {
  await store.connect(); const socket = sockets[0]; socket.ready(); await flush()
  const seen = []
  const handler = msg => seen.push(msg.n)
  const deliver = n => socket.receive({ version: 2, event: 'topic.message', topic: '/a', msg: { n } })
  store.subscribeTopic('/a', 'std_msgs/msg/Float64', handler)
  deliver(1)
  socket.reply(socket.last('topics.subscribe')); await flush()
  store.unsubscribeTopic('/a', handler)
  deliver(2)
  store.subscribeTopic('/a', 'std_msgs/msg/Float64', handler)
  deliver(3)
  socket.reply(socket.last('topics.unsubscribe')); await flush()
  deliver(4)
  socket.reply(socket.last('topics.subscribe')); await flush()
  deliver(5)
  assert.deepEqual(seen, [1, 4, 5])
}))

test('old subscribe cleanup cannot delete the new generation request; manual reconnect retains callbacks', () => harness(async ({ store, sockets }) => {
  const handler = () => {}
  await store.connect(); sockets[0].ready(); await flush()
  store.subscribeTopic('/a', 'std_msgs/msg/Float64', handler)
  await store.reconnect(); sockets[1].ready(); await flush()
  store.subscribeTopic('/a', 'std_msgs/msg/Float64', handler)
  assert.equal(sockets[1].sent.filter(m => m.method === 'topics.subscribe').length, 1)
  sockets[1].reply(sockets[1].last('topics.subscribe')); await flush()
  assert.deepEqual(store.subscribedTopics, ['/a'])
}))

test('handshake and heartbeat timeouts close the old socket and schedule recovery', () => harness(async ({ store, sockets, timer }) => {
  await store.connect(); timer(10000)
  assert.ok(sockets[0].closed)
  timer(25)
  const socket = sockets[1]; socket.readyState = 1
  socket.receive({ version: 2, event: 'hello', capabilities: { protocol_version: 2 } })
  timer(10000); await flush()
  assert.ok(socket.closed)
  assert.equal(store.isConnected, false)
  timer(25); assert.equal(sockets.length, 3)
}))

test('publish waits for submitted acknowledgement and blocks a concurrent duplicate click', () => harness(async ({ store, sockets }) => {
  await store.connect(); const socket = sockets[0]; socket.ready(); await flush()
  const command = store.publishMessage('/goal_pose', 'geometry_msgs/msg/PoseStamped', {})
  await assert.rejects(store.publishMessage('/goal_pose', 'geometry_msgs/msg/PoseStamped', {}), /正在提交/)
  assert.equal(socket.sent.filter(m => m.method === 'topics.publish').length, 1)
  socket.reply(socket.last('topics.publish'), { status: 'submitted', execution: 'unknown' })
  assert.equal(await command, true)
  assert.deepEqual(store.publishingTopics, [])
}))

test('point cloud consumers share ordered delivery only while requested, including across reconnect', () => harness(async ({ store, sockets, timer }) => {
  await store.connect()
  const socket = sockets[0]
  socket.ready()
  const topic = '/deltas'
  const type = 'sensor_msgs/msg/PointCloud2'
  const chart = [], cloud = []
  const history = msg => cloud.push(msg.x)
  store.subscribeTopic(topic, type, msg => chart.push(msg.x))
  assert.equal(socket.last('topics.subscribe').params.incremental, undefined)
  socket.reply(socket.last('topics.subscribe')); await flush()
  store.subscribeTopic(topic, type, history, { incremental: true })
  socket.reply(socket.last('topics.unsubscribe')); await flush()
  assert.equal(socket.last('topics.subscribe').params.incremental, true)
  socket.reply(socket.last('topics.subscribe')); await flush()
  socket.onclose({ code: 1006 })
  timer(25)
  const next = sockets[1]
  next.ready()
  assert.equal(next.last('topics.subscribe').params.incremental, true)
  next.reply(next.last('topics.subscribe')); await flush()
  next.receive({ version: 2, op: 'publish', topic, msg: { x: 1 } })
  store.unsubscribeTopic(topic, history)
  next.reply(next.last('topics.unsubscribe')); await flush()
  assert.equal(next.last('topics.subscribe').params.incremental, undefined)
  next.reply(next.last('topics.subscribe')); await flush()
  next.receive({ version: 2, op: 'publish', topic, msg: { x: 2 } })
  assert.deepEqual(chart, [1, 2])
  assert.deepEqual(cloud, [1])
}))
