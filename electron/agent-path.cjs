const fs = require('node:fs')
const path = require('node:path')
const os = require('node:os')
const crypto = require('node:crypto')

function endpoint(session) {
  if (!/^[a-zA-Z0-9_-]{1,32}$/.test(session)) throw Error('Use 1–32 letters, digits, _ or - for the session')
  const dir = path.join(os.tmpdir(), 'kosmo-' + process.getuid())
  try { fs.mkdirSync(dir, {mode: 0o700}) } catch (e) { if (e.code !== 'EEXIST') throw e }
  const st = fs.lstatSync(dir)
  if (!st.isDirectory() || st.uid !== process.getuid() || (st.mode & 0o077)) throw Error('Unsafe socket directory')
  const id = crypto.createHash('sha256').update(fs.realpathSync(__dirname)+'/'+session).digest('hex').slice(0,16)
  const socket = path.join(dir, id+'.sock')
  if (Buffer.byteLength(socket) > 102) throw Error('Socket path too long')
  return {socket,profile:path.join(dir,id+'-profile')}
}
module.exports = {endpoint}
