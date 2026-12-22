// Standstill interlock only. No imports or sensor source. No links to actuators.
self.onmessage = ({data}) => {
  const valid = data && Object.keys(data).length === 1 &&
    ['frontier','topology','reactive'].includes(data.strategy)
  self.postMessage({command:'STOP',reason:valid ? 'NO_OBSERVATION':'REJECTED_INPUT'})
}
