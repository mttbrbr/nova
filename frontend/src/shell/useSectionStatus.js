import { useEffect, useState } from 'react';
import { request } from '../backend.js';

// Which sections of the open version have a result, for the dots of the rail. A section page announces a finished run
// with announceSectionRun(); the status is read again then and whenever the page changes.
const EVENT = 'nova:section-run';
export const announceSectionRun = () => window.dispatchEvent(new Event(EVENT));

// the section API of each type and, for each of its stored runs, the sections it fills
const SOURCES = {
  hawt: ['wind', { site: ['system'], power: ['power'], dynamics: ['dynamics'], acoustics: ['acoustics'] }],
  vawt: ['wind', { site: ['system'], power: ['power'], dynamics: ['dynamics'], acoustics: ['acoustics'] }],
  marine: ['marine', { propulsion: ['system', 'power'], wake: ['dynamics'], acoustics: ['acoustics'] }],
  propeller: ['propeller', { requirements: ['system'], motor: ['power'], installation: ['dynamics', 'acoustics'] }],
  drone: ['drone', { performance: ['system', 'power'], flight: ['dynamics'], acoustics: ['acoustics'] }],
};

export default function useSectionStatus({ simulationId, projectType, rotorRun, phase }) {
  const [status, setStatus] = useState({});
  const [tick, setTick] = useState(0);
  useEffect(() => {
    const listener = () => setTick((t) => t + 1);
    window.addEventListener(EVENT, listener);
    return () => window.removeEventListener(EVENT, listener);
  }, []);
  useEffect(() => {
    if (!simulationId) { setStatus({}); return undefined; }
    let current = true;
    const [api, fills] = SOURCES[projectType] || [];
    Promise.all([
      api ? request(`/v2/simulations/${simulationId}/${api}/runs`).catch(() => ({})) : {},
      projectType === 'drone' ? [] : request(`/v2/simulations/${simulationId}/structure/runs`).catch(() => []),
    ]).then(([runs, structure]) => {
      if (!current) return;
      const done = { design: Boolean(rotorRun), structure: structure.length > 0 };
      Object.entries(runs || {}).forEach(([action, run]) => (fills?.[action] || []).forEach((section) => { if (run?.result) done[section] = true; }));
      if (projectType === 'drone') done.structure = Boolean(runs?.performance?.result?.summary?.frame_modes);
      setStatus(done);
    });
    return () => { current = false; };
  }, [simulationId, projectType, rotorRun, phase, tick]);
  return status;
}
