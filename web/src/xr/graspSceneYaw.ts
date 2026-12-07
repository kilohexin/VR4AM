import {Quaternion, Vector3} from 'three';
import type {Quat} from '../protocol/messages';

/** Align the prepared LM3 tool (-X in the GLB scene) with the operator's forward. */
export function graspSceneYaw(head: Quat): number | null {
  if (!head.every(Number.isFinite) || Math.abs(Math.hypot(...head)-1) >= 1e-3) return null;
  const forward = new Vector3(0, 0, -1).applyQuaternion(new Quaternion(...head));
  if (Math.hypot(forward.x, forward.z) < .3) return null;
  return Math.atan2(forward.z, -forward.x);
}
