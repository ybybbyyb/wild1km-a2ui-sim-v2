import type { RsiSimulationEngine } from './rsiEngine';
import type {
  CameraMode,
  InMotionAnomalyEvent,
  LlmProposerConfig,
  SceneId,
  TerrainData,
} from './types';

type FrameListener = () => void;

class SimRuntimeStore {
  public terrain: TerrainData | null = null;
  public engine: RsiSimulationEngine | null = null;
  private frameListeners = new Set<FrameListener>();
  private goalHandler: ((x: number, y: number) => void) | null = null;
  private cameraHandler: ((mode: CameraMode) => void) | null = null;
  private applyCampaignHandler: ((campaignId: string) => void) | null = null;
  private llmEvolveHandler:
    | ((
        config: LlmProposerConfig,
        rounds: number,
        anomaly?: InMotionAnomalyEvent | null
      ) => Promise<void>)
    | null = null;
  private checkoutVersionHandler: ((generation: number) => void) | null = null;
  private sceneSwitchHandler: ((sceneId: SceneId) => void) | null = null;

  public llmBusy = false;
  public llmStage = '';
  public llmLastError: string | null = null;
  public llmProgress: { current: number; total: number } | null = null;

  public inMotionWatchEnabled = true;
  public autoEvolveOnAnomaly = true;
  public liveAnomalies: InMotionAnomalyEvent[] = [];
  public activeLlmConfig: LlmProposerConfig = {
    provider: 'gemini',
    endpoint: 'https://generativelanguage.googleapis.com/v1beta/models/{model}:generateContent',
    model: 'gemini-helium',
    thinkingLevel: 'low',
    temperature: 0.25,
    apiKey: '',
  };

  public subscribeFrame(fn: FrameListener): () => void {
    this.frameListeners.add(fn);
    return () => {
      this.frameListeners.delete(fn);
    };
  }

  public getListenerCount(): number {
    return (
      this.frameListeners.size +
      (this.goalHandler ? 1 : 0) +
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

  public setGoalHandler(fn: (x: number, y: number) => void): void {
    this.goalHandler = fn;
  }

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

  public setLlmEvolveHandler(
    fn:
      | ((
          config: LlmProposerConfig,
          rounds: number,
          anomaly?: InMotionAnomalyEvent | null
        ) => Promise<void>)
      | null
  ): void {
    this.llmEvolveHandler = fn;
  }

  public async triggerLlmEvolution(
    config: LlmProposerConfig,
    rounds = 1,
    anomaly?: InMotionAnomalyEvent | null
  ): Promise<void> {
    if (!this.llmEvolveHandler) return;
    await this.llmEvolveHandler(config, rounds, anomaly);
  }

  public setActiveLlmConfig(config: LlmProposerConfig): void {
    this.activeLlmConfig = { ...config };
  }

  public setInMotionWatch(enabled: boolean): void {
    this.inMotionWatchEnabled = enabled;
    this.emitFrame();
  }

  public setAutoEvolveOnAnomaly(enabled: boolean): void {
    this.autoEvolveOnAnomaly = enabled;
    this.emitFrame();
  }

  public recordLiveAnomaly(event: InMotionAnomalyEvent): void {
    this.liveAnomalies = [event, ...this.liveAnomalies].slice(0, 16);
    this.emitFrame();
  }

  public clearLiveAnomalies(): void {
    this.liveAnomalies = [];
    this.emitFrame();
  }

  public setCheckoutVersionHandler(fn: ((generation: number) => void) | null): void {
    this.checkoutVersionHandler = fn;
  }

  public triggerCheckoutVersion(generation: number): void {
    this.checkoutVersionHandler?.(generation);
  }

  public setSceneSwitchHandler(fn: ((sceneId: SceneId) => void) | null): void {
    this.sceneSwitchHandler = fn;
  }

  public triggerSceneSwitch(sceneId: SceneId): void {
    this.sceneSwitchHandler?.(sceneId);
  }

  public setLlmStatus(patch: {
    busy?: boolean;
    stage?: string;
    error?: string | null;
    progress?: { current: number; total: number } | null;
  }): void {
    if (patch.busy !== undefined) this.llmBusy = patch.busy;
    if (patch.stage !== undefined) this.llmStage = patch.stage;
    if (patch.error !== undefined) this.llmLastError = patch.error;
    if (patch.progress !== undefined) this.llmProgress = patch.progress;
    this.emitFrame();
  }
}

export const simRuntimeStore = new SimRuntimeStore();
