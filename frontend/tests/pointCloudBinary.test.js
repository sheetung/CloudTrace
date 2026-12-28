import assert from 'node:assert/strict'
import test from 'node:test'
import { CLOUD_CODEC } from '../src/utils/cloudCodec.js'

import {
  decodePointCloudBinaryFrame,
  POINTCLOUD_BINARY_TRANSPORT
} from '../src/utils/pointCloudBinary.js'

const encodeFrame = (metadata, payload) => {
  const metadataBytes = new TextEncoder().encode(JSON.stringify(metadata))
  const payloadOffset = (12 + metadataBytes.length + 3) & ~3
  const frame = new ArrayBuffer(payloadOffset + payload.length)
  const bytes = new Uint8Array(frame)
  bytes.set([0x52, 0x56, 0x50, 0x43], 0)
  const view = new DataView(frame)
  view.setUint8(4, 1)
  view.setUint32(8, metadataBytes.length, true)
  bytes.set(metadataBytes, 12)
  bytes.set(payload, payloadOffset)
  return { frame, payloadOffset }
}

test('decodes aligned pointcloud-binary-v1 WebSocket frames', () => {
  const metadata = {
    op: 'publish',
    topic: '/points',
    msg: { width: 1, height: 1, data_encoding: POINTCLOUD_BINARY_TRANSPORT }
  }
  const payload = new Uint8Array([0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11])
  const { frame, payloadOffset } = encodeFrame(metadata, payload)

  const message = decodePointCloudBinaryFrame(frame)

  assert.equal(message.topic, '/points')
  assert.equal(message.msg.data_encoding, POINTCLOUD_BINARY_TRANSPORT)
  assert.equal(message.msg.data.buffer, frame)
  assert.equal(message.msg.data.byteOffset, payloadOffset)
  assert.deepEqual([...message.msg.data], [...payload])
})

test('rejects unrelated binary WebSocket frames', () => {
  assert.throws(
    () => decodePointCloudBinaryFrame(new Uint8Array(12)),
    /未知的 WebSocket 二进制帧/
  )
})

const compressed = (block, options) => {
  const msg = { codec: CLOUD_CODEC, width: 8, height: 2, point_step: 2, row_step: 16, ...options }
  return decodePointCloudBinaryFrame(encodeFrame({ op: 'publish', msg }, block).frame).msg
}

test('a shuffled LZ4 block restores overlapping runs, organized rows and original byte order', () => {
  const block = [0x1b, 7, 1, 0, 0x16, 9, 1, 0, 0x50, 1, 2, 3, 4, 5]
  const msg = compressed(block, { is_bigendian: true })
  assert.deepEqual([...msg.data], Array(11).fill([7, 9]).flat().concat(7, 1, 7, 2, 7, 3, 7, 4, 7, 5))
  assert.equal(msg.codec, undefined)
  assert.equal(msg.is_bigendian, true)
  assert.equal(msg.data_encoding, POINTCLOUD_BINARY_TRANSPORT)
  const long = compressed([0x1f, 3, 1, 0, 255, 0, 0x50, 4, 5, 6, 7, 8],
    { width: 280, height: 1, point_step: 1, row_step: 280 })
  assert.deepEqual([...long.data], Array(275).fill(3).concat(4, 5, 6, 7, 8))
})

test('rejects invalid compressed sizes, truncated lengths, offsets and output overruns', () => {
  for (const block of [[], [0xf0, 255], [0x11], [0x10, 3, 1], [0x10, 3, 0, 0],
    [0x10, 3, 2, 0], [0x1f, 3, 1, 0, 255], [0x1f, 3, 1, 0, 31], [0x10, 1]]) {
    assert.throws(() => compressed(block), /LZ4/)
  }
  for (const options of [{ height: 0 }, { row_step: 17 }, { width: '8' },
    { height: 2 ** 30 }, { point_step: 0 }, { height: -2 }]) {
    assert.throws(() => compressed([0], options), /LZ4/)
  }
  assert.throws(() => compressed([0], { codec: 'unknown' }), /压缩格式/)
})
