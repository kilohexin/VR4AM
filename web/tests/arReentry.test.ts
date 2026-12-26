import {expect, it, vi} from 'vitest';
import {WebXRManager} from 'three/src/renderers/webxr/WebXRManager.js';
import type {WebGLRenderer} from 'three';
import {SimulationScene} from '../src/scenes/simulationScene';
import {XRSessionController, type XRSessionStatus} from '../src/xr/session';

// Use the installed Three.js manager. A projection layer belongs to exactly one XRSession.
class Headset {
  environmentBlendMode = 'alpha-blend';
  inputSources = [];
  ended = false;
  listeners = new Set<() => void>();
  errors: unknown[] = [];
  requestReferenceSpace = async () => ({});
  requestAnimationFrame = vi.fn(() => 1);
  cancelAnimationFrame = vi.fn();
  updateRenderState = vi.fn();
  addEventListener(name: string, listener: () => void) {
    if (name === 'end') this.listeners.add(listener);
  }
  removeEventListener(name: string, listener: () => void) {
    if (name === 'end') this.listeners.delete(listener);
  }
  async end() {
    await Promise.resolve();
    this.ended = true;
    for (const fn of [...this.listeners]) {
      try { fn(); } catch (error) { this.errors.push(error); }
    }
  }
}

it.each(['headset', 'page'])('releases projection layers across A/B/C AR entries via %s exit', async via => {
  const bindings: Headset[] = [];
  vi.stubGlobal('XRWebGLBinding', class {
    constructor(private owner: Headset) { bindings.push(owner); }
    createProjectionLayer() {
      if (this.owner.ended) throw new DOMException('ended session', 'InvalidStateError');
      return {textureWidth: 64, textureHeight: 64};
    }
  });
  vi.stubGlobal('requestAnimationFrame', vi.fn(() => 1));
  vi.stubGlobal('cancelAnimationFrame', vi.fn());
  try {
    const renderer = {
      getRenderTarget: () => null, setRenderTarget: vi.fn(), getPixelRatio: () => 1,
      setPixelRatio: vi.fn(), getSize: vi.fn(), setSize: vi.fn(), setAnimationLoop: vi.fn(),
    };
    const xr = new WebXRManager(renderer as unknown as WebGLRenderer,
      {getContextAttributes: () => ({xrCompatible: true, depth: true})} as unknown as WebGLRenderingContext);
    const host: SimulationScene = Object.assign(Object.create(SimulationScene.prototype), {
      renderer: {...renderer, xr}, started: true, animationHandle: null,
      desktopInput: {setXROwned: vi.fn()}, vrSafetyPanel: {setVisible: vi.fn()},
      controllerHints: {setVisible: vi.fn()}, targetMarker: {}, startArPreview: vi.fn(),
      workspacePlacement: {endSession: vi.fn()}, robotVisualRoot: {position: {set: vi.fn()}, rotation: {}},
      updateXRPresentation: vi.fn(),
    });
    const sessions: Headset[] = [];
    const statuses: XRSessionStatus[] = [];
    const controller = new XRSessionController({
      host, xr: {requestSession: async () => {
        const session = new Headset(); sessions.push(session); return session;
      }} as unknown as XRSystem,
      onDisarm: vi.fn(), onLockReset: vi.fn(), onController: vi.fn(), onFrame: vi.fn(),
      onStatus: status => statuses.push(status),
    });
    for (let i=0; i<3; i++) {
      await controller.enterAR();
      expect(statuses.at(-1), `entry ${i+1}, previous errors: ${sessions[i-1]?.errors}`).toEqual({state:'active',mode:'immersive-ar'});
      const session = sessions[i];
      expect(bindings[i]).toBe(session);
      if (via === 'headset') await session.end();
      await controller.exitVR();
      expect(statuses.at(-1)?.state).toBe('idle');
    }
    for (const session of sessions) {
      expect(session.errors).toEqual([]);
      expect(session.cancelAnimationFrame).toHaveBeenCalledOnce();
      expect(session.listeners.size).toBe(0);
    }
    expect(xr.isPresenting).toBe(false);
    expect(xr.getSession()).toBeNull();
  } finally {
    vi.unstubAllGlobals();
  }
});
