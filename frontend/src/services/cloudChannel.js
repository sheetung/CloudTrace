import { createRosTransport } from './rosTransport.js'
import { CLOUD_CODEC } from '../utils/cloudCodec.js'

export const supportsCloudChannel = codec => codec === CLOUD_CODEC || codec === 'compact-v1'

// One data-only connection per workbench, opened on first cloud subscription.
// It has its own acknowledgements and no path for sending flight commands.
export function createCloudChannel(url, onData, onFailure) {
  const transport = createRosTransport()
  const pending = new Map()
  let socket
  let closed = false
  let nextId = 0
  let codec
  let accepted
  let rejected
  const ready = new Promise((resolve, reject) => { accepted = resolve; rejected = reject })

  const close = () => {
    if (closed) return
    closed = true
    clearTimeout(handshake)
    if (socket) {
      socket.onmessage = socket.onclose = socket.onerror = null
      try { socket.close(1000, 'Cloud channel closed') } catch { /* already closed */ }
    }
    const error = new Error('点云通道已关闭')
    rejected(error)
    for (const request of pending.values()) {
      clearTimeout(request.timer)
      request.reject(error)
    }
    pending.clear()
    transport.reset()
  }
  function fail() {
    if (closed) return
    close()
    onFailure()
  }
  const handshake = setTimeout(fail, 5000)
  const connect = () => {
    socket = new WebSocket(url)
    socket.binaryType = 'arraybuffer'
    socket.onclose = socket.onerror = fail
    socket.onmessage = event => {
      if (closed) return
      try {
        const reply = transport.decode(event.data)
        if (!reply) return
        if (!codec) {
          codec = reply.capabilities?.pointcloud_codec
          if (reply.op !== 'connection_info' || reply.protocol_version !== 2 || !supportsCloudChannel(codec)) return fail()
          clearTimeout(handshake)
          accepted()
          return
        }
        if (reply.op === 'publish') {
          onData(reply.topic, reply.msg)
          return
        }
        const request = pending.get(reply.id)
        if (!request) return
        clearTimeout(request.timer)
        pending.delete(reply.id)
        if (reply.op === 'error') request.reject(new Error(reply.error))
        else request.resolve(reply)
      } catch {
        fail()
      }
    }
  }

  const request = async (op, params) => {
    if (op !== 'subscribe' && op !== 'unsubscribe') throw new Error('点云通道只支持订阅')
    if (!socket && !closed) {
      try { connect() } catch { fail() }
    }
    await ready
    if (closed) throw new Error('点云通道已关闭')
    return new Promise((resolve, reject) => {
      const id = 'cloud_' + ++nextId
      pending.set(id, { resolve, reject, timer: setTimeout(fail, 10000) })
      const msg = { op, id, ...params }
      if (op === 'subscribe') msg.pointcloud_codec = codec
      try { socket.send(transport.encode(msg)) } catch { fail() }
    })
  }
  return { request, close }
}
