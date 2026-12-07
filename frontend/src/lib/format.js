// Small display helpers shared by the Library and the version lists.

// "just now", "5 min ago", "2 h ago", "yesterday", "3 Dec", "3 Dec 2025"; the full date goes in a title.
export function relativeTime(iso, now = Date.now()) {
  if (!iso) return '—';
  const date = new Date(iso);
  const seconds = (now - date.getTime()) / 1000;
  if (!Number.isFinite(seconds)) return '—';
  if (seconds < 60) return 'just now';
  if (seconds < 3600) return `${Math.floor(seconds / 60)} min ago`;
  const today = new Date(now); today.setHours(0, 0, 0, 0);
  if (date >= today) return `${Math.floor(seconds / 3600)} h ago`;
  if (date >= new Date(today.getTime() - 86400000)) return 'yesterday';
  const sameYear = date.getFullYear() === new Date(now).getFullYear();
  return date.toLocaleDateString(undefined, sameYear ? { day: 'numeric', month: 'short' } : { day: 'numeric', month: 'short', year: 'numeric' });
}

export const fullTime = (iso) => iso ? new Date(iso).toLocaleString(undefined, { dateStyle: 'medium', timeStyle: 'short' }) : '';

// Solver identifiers as people read them: acronyms stay, the rest becomes words.
const ACRONYMS = { bemt: 'BEMT', llt: 'LLT', vlm: 'VLM', bem: 'BEM', dmst: 'DMST' };
export function modelName(id) {
  if (!id) return '';
  const key = String(id).toLowerCase();
  if (ACRONYMS[key]) return ACRONYMS[key];
  const words = key.replace(/_/g, ' ');
  return words.charAt(0).toUpperCase() + words.slice(1);
}
