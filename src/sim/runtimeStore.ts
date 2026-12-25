import type { RsiSimulationEngine } from './rsiEngine';
import type { CameraMode, TerrainData } from './types';

type FrameListener = () => void;

class SimRuntimeStore {
  public terrain: TerrainData | null = null;
  public engine: RsiSimulationEngine | null = null;
  private frameListeners = new Set<FrameListener>();
  private goalHandler: ((x: number, y: number) => void) | null = null;
  private clearHandler: (()=>void) | null = null;
  private cameraHandler: ((mode: CameraMode) => void) | null = null;
  private applyCampaignHandler: ((campaignId: string) => void) | null = null;

  public subscribeFrame(fn: FrameListener): () => void {
    this.frameListeners.add(fn);
    return () => {
      this.frameListeners.delete(fn);
    };
  }

  public getListenerCount(): number {
    return (
      this.frameListeners.size +
      (this.goalHandler ? 1 : 0) + (this.clearHandler ? 1 : 0) +
      (this.cameraHandler ? 1 : 0) +
      (this.applyCampaignHandler ? 1 : 0)
    );
  }

  public getFrameListenerCount(): number {
    return this.frameListeners.size;
  }

  public emitFrame(): void {
    for (const fn of this.frameListeners) {
      fn();
    }
  }

  public setGoalHandler(fn: ((x: number, y: number) => void) | null): void {
    this.goalHandler = fn;
  }

  public setClearGoalHandler(fn:(()=>void)|null) { this.clearHandler = fn; }
  public clearCustomGoal() { this.clearHandler?.(); }

  public triggerCustomGoal(x: number, y: number): void {
    this.goalHandler?.(x, y);
  }

  public setCameraHandler(fn: ((mode: CameraMode) => void) | null): void {
    this.cameraHandler = fn;
  }

  public triggerCameraMode(mode: CameraMode): void {
    this.cameraHandler?.(mode);
  }

  public setApplyCampaignHandler(fn: ((campaignId: string) => void) | null): void {
    this.applyCampaignHandler = fn;
  }

  public triggerApplyCampaign(campaignId: string): void {
    this.applyCampaignHandler?.(campaignId);
  }
}

export const simRuntimeStore = new SimRuntimeStore();
