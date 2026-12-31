/// Capitalise the first letter for display. falsy input is returned unchanged
export function cap(s) {
  return s ? s.charAt(0).toUpperCase() + s.slice(1) : s;
}
