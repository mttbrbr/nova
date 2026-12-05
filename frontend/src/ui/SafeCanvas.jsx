import { Canvas, events as pointerEvents } from '@react-three/fiber';

// react-three-fiber connects pointer events to the canvas container once WebGL is ready; when a page leaves before that
// (fast section changes, a result replacing a ready card) the container is already gone and connect throws on null.
const guardedEvents = (store) => {
  const manager = pointerEvents(store);
  return { ...manager, connect: (target) => { if (target) manager.connect?.(target); } };
};

export default function SafeCanvas(props) {
  return <Canvas events={guardedEvents} {...props} />;
}
