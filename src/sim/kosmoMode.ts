// Keep the model, physics layer and UI in sync, including in-app scene switches.
export function kosmoMode(search = typeof location === 'undefined' ? '' : location.search) {
  const query = new URLSearchParams(search);
  const visual = query.get('visual');
  const solid = !visual || visual === 'solid';
  return { solid, trench: solid && query.get('trench_candidate') !== '0' };
}
