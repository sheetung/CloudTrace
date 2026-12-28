// One independent LZ4 block per RVPC frame, with byte planes transposed.
// No dictionary or previous frame is needed after a gap or a reconnect.
export const CLOUD_CODEC = 'shuffle-lz4-v1'
const MAX_BYTES = 16 * 1024 * 1024
const invalid = () => { throw new Error('无效的 LZ4 点云数据') }

function expandBlock(input, output) {
  let i = 0
  let j = 0
  const length = base => {
    if (base !== 15) return base
    while (i < input.length) {
      const n = input[i++]
      base += n
      if (n !== 255) return base
    }
    invalid()
  }
  while (i < input.length) {
    const token = input[i++]
    const literals = length(token >>> 4)
    if (i + literals > input.length || j + literals > output.length) invalid()
    output.set(input.subarray(i, i + literals), j)
    i += literals
    j += literals
    if (i === input.length) {
      if (j !== output.length) invalid()
      return
    }
    if (i + 2 > input.length) invalid()
    const distance = input[i] | (input[i + 1] << 8)
    i += 2
    const count = length(token & 15) + 4
    if (!distance || distance > j || j + count > output.length) invalid()
    // Overlap is intentional: distance=1 repeats the last byte.
    const end = j + count
    while (j < end) {
      output[j] = output[j - distance]
      j++
    }
  }
  invalid()
}

export function decodeCloudPayload(msg, input) {
  if (msg.codec === undefined) return input
  if (msg.codec !== CLOUD_CODEC) throw new Error('不支持的点云压缩格式')
  const { width, height, point_step: stride, row_step: row } = msg
  const size = row * height
  if (![width, height, stride, row].every(v => Number.isSafeInteger(v) && v > 0) ||
      stride > 256 || width * stride !== row || size > MAX_BYTES ||
      !input.length || input.length >= size || size > 255 * input.length) invalid()
  const planes = new Uint8Array(size)
  expandBlock(input, planes)
  const data = new Uint8Array(size)
  const n = width * height
  for (let c = 0; c < stride; c++) {
    for (let src = c * n, dst = c; dst < size; src++, dst += stride) data[dst] = planes[src]
  }
  return data
}
