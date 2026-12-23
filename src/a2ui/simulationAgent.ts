import type { ReactCatalogComponent } from '@a2ui/react';
import { MessageProcessor, type ActionPayload, type DataSubscription } from '@a2ui/web_core';
import {
  CONTROLLER_PROFILES,
  createDefaultUnderlyingModules,
  formatBackendLabel,
  getDefaultMechanismsForModule,
  MAPPING_PROFILES,
  ROBOT_PROFILES,
  RSI_NAV_PROFILES,
  SCENE_PROFILES,
  SLAM_PROFILES,
} from '../sim/profiles';
import {
  validateExportedPolicyContract,
  type ExportedPythonPolicy,
} from '../sim/pythonPolicyBridge';
import { RsiSimulationEngine } from '../sim/rsiEngine';
import { simRuntimeStore } from '../sim/runtimeStore';
import { loadSceneTerrain } from '../sim/terrainLoader';
import type {
  GuardRule,
  InMotionAnomalyEvent,
  InMotionAnomalyKind,
  LlmProposalInput,
  LlmProposerConfig,
  LocalControllerId,
  MappingId,
  PolicySourceId,
  RobotId,
  RsiMechanismFlags,
  RsiNavModuleId,
  SceneId,
  SimConfig,
  SlamId,
  TaskRoute,
  TerrainData,
} from '../sim/types';
import { WILD_SIM_CATALOG_ID, wildSimCatalog } from './catalog';

interface CampaignSummaryEntry {
  campaignId: string;
  timestamp: string;
  file: string;
  config: {
    sceneId: SceneId;
    sceneName: string;
    robotId: RobotId;
    slamId: SlamId;
    mappingId: MappingId;
    rsiNavModuleId: RsiNavModuleId;
    moduleName: string;
    asyncLatencyNoise: boolean;
    dynamicObstacles: boolean;
    generationsRequested: number;
  };
  totalRolloutSteps: number;
  elapsedSec: number;
  stats: {
    promotedCount: number;
    rejectedCount: number;
    cegisRepairs: number;
  };
  final: {
    versionLabel: string;
    policyHash: string;
    params: {
      marginBonusM: number;
      reviewCadence: number;
      speedBonusMps: number;
    };
    guardRules: GuardRule[];
  };
  deltas: {
    devDeltaSr: number;
    devDeltaSpl: number;
    devDeltaTimeSec: number;
    protDeltaSr: number;
    protDeltaSpl: number;
    protDeltaTimeSec: number;
    confirmDeltaSr: number;
    confirmDeltaSpl: number;
    confirmDeltaTimeSec: number;
    confirmDeltaCollisions: number;
    confirmDeltaContacts: number;
  };
  reproduceCmd?: string;
}

interface ProtocolLogEntry {
  id: number;
  ts: string;
  direction: 'AGENT -> RENDERER' | 'RENDERER -> AGENT';
  kind: string;
  payload: unknown;
}

type SplitKey = 'dev' | 'protection' | 'confirm';

export class WildSimA2uiAgent {
  public readonly processor: MessageProcessor<ReactCatalogComponent>;
  public readonly engine: RsiSimulationEngine;
  private terrain: TerrainData;
  private subs: DataSubscription<unknown>[] = [];
  private protocolLogs: ProtocolLogEntry[] = [];
  private totalMsgCount = 0;
  private lastEventName = 'init';
  private activeSplit: SplitKey = 'dev';
  private suppressControlSync = false;
  private pendingUnderlyingSync = false;
  private disposed = false;
  private lastObsSimTime = 0;
  private lastObsGateBlocks = 0;
  private lastObsContacts = 0;
  private progressAnchorTime = 0;
  private progressAnchorDist = Infinity;
  private lastAnomalyWallMs = 0;
  private lastTerminalOutcomeKey = '';
  private sceneLoadSeq = 0;
  private isaac45Summary: Record<string, unknown> = {};
  private campaignsList: CampaignSummaryEntry[] = [];
  private exportedPythonPolicy: ExportedPythonPolicy | null = null;

  constructor(terrain: TerrainData) {
    this.terrain = terrain;
    const defaultRoute = terrain.tasks.splits.dev[0];
    const initialConfig: SimConfig = {
      sceneId: terrain.sceneId,
      robotId: 'go2',
      slamId: 'fast_livo2',
      mappingId: '3dgs_physics',
      rsiNavEnabled: true,
      rsiNavModuleId: 'regime_cegis_54d',
      underlyingModules: createDefaultUnderlyingModules('regime_cegis_54d', 'ts_demo_template'),
      routeId: defaultRoute.route_id,
      asyncLatencyNoise: false,
      dynamicObstacles: false,
      speedMultiplier: 1.5,
      cameraMode: 'follow',
      customGoal: null,
      trenchPhysicsEnabled: Boolean(terrain.trenchSupport),
    };

    this.engine = new RsiSimulationEngine(terrain, initialConfig);
    simRuntimeStore.terrain = terrain;
    simRuntimeStore.engine = this.engine;

    this.processor = new MessageProcessor<ReactCatalogComponent>(
      [wildSimCatalog],
      (action) => this.handleAction(action),
      {
        version: 'v1.0',
        reportErrorsOnly: true,
        errorHandler: (err) => {
          console.error('[A2UI v1.0 Processor Error]', err);
        },
      }
    );

    simRuntimeStore.setGoalHandler((x, y) => {
      this.engine.updateConfig({ customGoal: [x, y] });
      this.recordEvent('RENDERER -> AGENT', 'customGoalClick', { x, y });
      this.syncAllSurfaces(true);
      simRuntimeStore.emitFrame();
    });

    simRuntimeStore.setApplyCampaignHandler((campaignId) => {
      this.applyCampaignPolicy(campaignId);
    });

    simRuntimeStore.setLlmEvolveHandler((cfg, rounds, anomaly) =>
      this.runLlmEvolutionRounds(cfg, rounds, anomaly)
    );
    simRuntimeStore.setCheckoutVersionHandler((gen) => {
      if (this.engine.checkoutPolicyVersion(gen)) {
        this.recordEvent('RENDERER -> AGENT', 'checkout_policy_version', { generation: gen });
        this.syncAllSurfaces(true);
        simRuntimeStore.emitFrame();
      }
    });
    simRuntimeStore.setSceneSwitchHandler((sceneId) => {
      if (!SCENE_PROFILES[sceneId] || sceneId === this.terrain.sceneId) return;
      this.emitToProcessor([
        {
          version: '1.0',
          updateDataModel: {
            surfaceId: 'control-surface',
            path: '/config/sceneId',
            value: [sceneId],
          },
        },
      ]);
    });

    this.bootstrapSurfaces();
    this.attachControlSubscriptions();
    this.syncAllSurfaces(true);
    void this.loadExternalEvidence();
  }

  private async loadExternalEvidence(): Promise<void> {
    if (typeof fetch !== 'function') return;
    let changed = false;
    try {
      const res = await fetch('/assets/isaac45/closed_loop_summary.json', { cache: 'no-store' });
      if (res.ok) {
        this.isaac45Summary = (await res.json()) as Record<string, unknown>;
        changed = true;
      }
    } catch {
      // Optional evidence file
    }
    try {
      const res = await fetch('/assets/rsi-campaigns/campaigns_index.json', { cache: 'no-store' });
      if (res.ok) {
        const doc = (await res.json()) as { campaigns?: CampaignSummaryEntry[] };
        if (Array.isArray(doc.campaigns)) {
          this.campaignsList = doc.campaigns;
          changed = true;
        }
      }
    } catch {
      // Optional campaigns archive
    }
    try {
      const res = await fetch('/assets/policies/step6_v2_evolved.json', { cache: 'no-store' });
      if (res.ok) {
        const pkg = (await res.json()) as ExportedPythonPolicy;
        validateExportedPolicyContract(pkg, { allowSyntheticExample: false });
        if (!this.disposed) {
          this.exportedPythonPolicy = pkg;
        }
      }
    } catch {
      // Optional Python policy export
    }
    if (changed && !this.disposed) {
      this.syncAllSurfaces(false);
    }
  }

  private syncUnderlyingControlModel(defer = false): void {
    if (defer) {
      if (this.pendingUnderlyingSync) return;
      this.pendingUnderlyingSync = true;
      queueMicrotask(() => {
        this.pendingUnderlyingSync = false;
        if (!this.disposed) this.syncUnderlyingControlModel(false);
      });
      return;
    }

    const dm = this.processor.getSurface('control-surface')?.dataModel;
    if (!dm) return;

    const cfg = this.engine.getConfig();
    const mods = this.engine.getEffectiveUnderlyingModules();
    const rsiNavModuleId: RsiNavModuleId = cfg.rsiNavModuleId ?? 'regime_cegis_54d';
    const rsiNavEnabled = Boolean(cfg.rsiNavEnabled) && mods.controllerId !== 'baseline_astar';

    const desired: Array<[string, unknown]> = [
      ['/config/rsiNavEnabled', rsiNavEnabled],
      ['/config/rsiNavModuleId', [rsiNavModuleId]],
      ['/config/controllerId', [mods.controllerId]],
      ['/config/policySource', [mods.policySource]],
      ['/config/mechRegimeRouter', mods.mechanisms.regimeRouter],
      ['/config/mechCegisRepair', mods.mechanisms.cegisRepair],
      ['/config/mechStatTravGate', mods.mechanisms.statTravGate],
      ['/config/mechSymbolicRules', mods.mechanisms.symbolicRules],
      ['/config/mechExtendedSurvey', mods.mechanisms.extendedSurvey],
      ['/config/mechBypassReplan', mods.mechanisms.bypassReplan],
      ['/config/isaac45RefEnabled', mods.isaac45RefEnabled],
    ];

    const msgs = desired
      .filter(([path, value]) => JSON.stringify(dm.get(path)) !== JSON.stringify(value))
      .map(([path, value]) => ({
        version: '1.0',
        updateDataModel: {
          surfaceId: 'control-surface',
          path,
          value,
        },
      }));

    if (msgs.length === 0) return;

    this.suppressControlSync = true;
    try {
      this.processor.processMessages(msgs as never);
    } finally {
      this.suppressControlSync = false;
    }
  }

  public applyCampaignPolicy(campaignId: string): void {
    const campaign = this.campaignsList.find((c) => c.campaignId === campaignId);
    if (!campaign) return;

    const applyToCurrentEngine = () => {
      const cfg = campaign.config;
      this.engine.updateConfig({
        robotId: cfg.robotId,
        slamId: cfg.slamId,
        mappingId: cfg.mappingId,
        rsiNavEnabled: true,
        rsiNavModuleId: cfg.rsiNavModuleId,
        asyncLatencyNoise: cfg.asyncLatencyNoise,
        dynamicObstacles: cfg.dynamicObstacles,
      });

      this.engine.applyVerifiedCampaignPolicy({
        campaignId: campaign.campaignId,
        versionLabel: campaign.final.versionLabel,
        moduleId: cfg.rsiNavModuleId,
        marginBonusM: campaign.final.params.marginBonusM,
        reviewCadence: campaign.final.params.reviewCadence,
        speedBonusMps: campaign.final.params.speedBonusMps,
        guardRules: campaign.final.guardRules,
        policyHash: campaign.final.policyHash,
      });

      this.suppressControlSync = true;
      this.emitToProcessor([
        {
          version: '1.0',
          updateDataModel: {
            surfaceId: 'control-surface',
            path: '/config/sceneId',
            value: [cfg.sceneId],
          },
        },
        {
          version: '1.0',
          updateDataModel: {
            surfaceId: 'control-surface',
            path: '/config/robotId',
            value: [cfg.robotId],
          },
        },
        {
          version: '1.0',
          updateDataModel: {
            surfaceId: 'control-surface',
            path: '/config/slamId',
            value: [cfg.slamId],
          },
        },
        {
          version: '1.0',
          updateDataModel: {
            surfaceId: 'control-surface',
            path: '/config/mappingId',
            value: [cfg.mappingId],
          },
        },
        {
          version: '1.0',
          updateDataModel: {
            surfaceId: 'control-surface',
            path: '/config/rsiNavEnabled',
            value: true,
          },
        },
        {
          version: '1.0',
          updateDataModel: {
            surfaceId: 'control-surface',
            path: '/config/rsiNavModuleId',
            value: [cfg.rsiNavModuleId],
          },
        },
        {
          version: '1.0',
          updateDataModel: {
            surfaceId: 'control-surface',
            path: '/config/asyncLatencyNoise',
            value: cfg.asyncLatencyNoise,
          },
        },
        {
          version: '1.0',
          updateDataModel: {
            surfaceId: 'control-surface',
            path: '/config/dynamicObstacles',
            value: cfg.dynamicObstacles,
          },
        },
      ]);
      this.suppressControlSync = false;
      this.syncUnderlyingControlModel();

      this.recordEvent('RENDERER -> AGENT', 'applyCampaignPolicy', {
        campaignId: campaign.campaignId,
        sceneId: cfg.sceneId,
        moduleId: cfg.rsiNavModuleId,
        policyHash: campaign.final.policyHash,
      });
      this.syncAllSurfaces(true);
      simRuntimeStore.emitFrame();
    };

    if (campaign.config.sceneId !== this.terrain.sceneId) {
      const targetId = campaign.config.sceneId;
      const targetMeta = SCENE_PROFILES[targetId];
      const mySeq = ++this.sceneLoadSeq;
      this.engine.pause();
      this.engine.getSnapshot().statusMessage = `正在切换至 ${targetMeta.shortName} 并应用策略 ${campaign.campaignId}...`;
      this.syncAllSurfaces(false);
      simRuntimeStore.emitFrame();

      loadSceneTerrain(targetId)
        .then((nextTerrain) => {
          if (mySeq !== this.sceneLoadSeq) return;
          this.terrain = nextTerrain;
          simRuntimeStore.terrain = nextTerrain;
          this.activeSplit = 'dev';
          this.engine.switchTerrain(nextTerrain);
          const firstRoute = nextTerrain.tasks.splits.dev[0];
          this.suppressControlSync = true;
          this.emitToProcessor([
            {
              version: '1.0',
              updateComponents: {
                surfaceId: 'control-surface',
                components: this.buildControlComponents('dev'),
              },
            },
            {
              version: '1.0',
              updateDataModel: {
                surfaceId: 'control-surface',
                path: '/config/routeSplit',
                value: ['dev'],
              },
            },
            {
              version: '1.0',
              updateDataModel: {
                surfaceId: 'control-surface',
                path: '/config/routeId',
                value: firstRoute ? [firstRoute.route_id] : ['dev_00'],
              },
            },
          ]);
          this.suppressControlSync = false;
          applyToCurrentEngine();
        })
        .catch((err) => {
          console.error('Failed to switch scene for campaign:', err);
          this.engine.getSnapshot().statusMessage = `应用策略 ${campaign.campaignId} 切换场景失败: ${
            err instanceof Error ? err.message : String(err)
          }`;
          this.syncAllSurfaces(false);
          simRuntimeStore.emitFrame();
        });
    } else {
      applyToCurrentEngine();
    }
  }

  private nowTs(): string {
    return new Date().toLocaleTimeString('zh-CN', { hour12: false });
  }

  private emitToProcessor(messages: Record<string, unknown>[], logToInspector = true): void {
    this.processor.processMessages(messages as never);
    if (logToInspector) {
      for (const msg of messages) {
        this.totalMsgCount++;
        const kind = Object.keys(msg).find((k) => k !== 'version') || 'message';
        this.protocolLogs.unshift({
          id: this.totalMsgCount,
          ts: this.nowTs(),
          direction: 'AGENT -> RENDERER',
          kind,
          payload: msg,
        });
      }
      if (this.protocolLogs.length > 24) {
        this.protocolLogs.length = 24;
      }
    }
  }

  private recordEvent(
    direction: 'AGENT -> RENDERER' | 'RENDERER -> AGENT',
    kind: string,
    payload: unknown
  ): void {
    this.totalMsgCount++;
    this.lastEventName = kind;
    this.protocolLogs.unshift({
      id: this.totalMsgCount,
      ts: this.nowTs(),
      direction,
      kind,
      payload,
    });
    if (this.protocolLogs.length > 24) {
      this.protocolLogs.length = 24;
    }
  }

  private routeOptionsForSplit(split: SplitKey): Array<{ label: string; value: string }> {
    const list: TaskRoute[] = this.terrain.tasks.splits[split] || [];
    return list.map((r) => ({
      label: `${r.route_id} (${r.goal_distance_m.toFixed(1)}m)`,
      value: r.route_id,
    }));
  }

  private buildControlComponents(split: SplitKey) {
    const splits = this.terrain.tasks.splits;
    return [
      {
        id: 'root',
        component: 'Column',
        align: 'stretch',
        children: [
          'ctrl_card_actions',
          'ctrl_card_scene',
          'ctrl_card_robot',
          'ctrl_card_slam',
          'ctrl_card_mapping',
          'ctrl_card_rsi_nav',
          'ctrl_card_route',
          'ctrl_card_faults',
        ],
      },
      { id: 'ctrl_card_actions', component: 'Card', child: 'actions_col' },
      {
        id: 'actions_col',
        component: 'Column',
        align: 'stretch',
        children: ['actions_title', 'actions_row_main', 'actions_row_policy', 'btn_training', 'btn_rsi'],
      },
      { id: 'actions_title', component: 'Text', text: '仿真运行控制 (A2UI 1.0)', variant: 'caption' },
      {
        id: 'actions_row_main',
        component: 'Row',
        justify: 'spaceBetween',
        align: 'center',
        children: ['btn_run', 'btn_reset'],
      },
      {
        id: 'btn_run',
        component: 'Button',
        child: 'btn_run_text',
        variant: 'primary',
        weight: 2,
        action: { event: { name: 'toggle_run' } },
      },
      { id: 'btn_run_text', component: 'Text', text: { '@path': '/ui/runButtonLabel' } },
      {
        id: 'btn_reset',
        component: 'Button',
        child: 'btn_reset_text',
        variant: 'default',
        weight: 1,
        action: { event: { name: 'reset_sim' } },
      },
      { id: 'btn_reset_text', component: 'Text', text: '重置回合' },
      {
        id: 'actions_row_policy',
        component: 'Row',
        justify: 'spaceBetween',
        align: 'center',
        children: ['btn_load_py_policy', 'btn_ts_demo_mode'],
      },
      {
        id: 'btn_load_py_policy',
        component: 'Button',
        child: 'btn_load_py_policy_text',
        variant: 'default',
        weight: 1,
        action: { event: { name: 'load_python_policy' } },
      },
      { id: 'btn_load_py_policy_text', component: 'Text', text: '加载 Python 演化策略' },
      {
        id: 'btn_ts_demo_mode',
        component: 'Button',
        child: 'btn_ts_demo_mode_text',
        variant: 'default',
        weight: 1,
        action: { event: { name: 'use_ts_demo_mode' } },
      },
      { id: 'btn_ts_demo_mode_text', component: 'Text', text: 'TS 演示模式' },
      {
        id: 'btn_training', component:'Button', child:'btn_training_text', variant:'default',
        action:{event:{name:'load_training_limits'}},
      },
      {id:'btn_training_text',component:'Text',text:'复测第 2 代 · Python 训练参数'},
      {
        id: 'btn_rsi',
        component: 'Button',
        child: 'btn_rsi_text',
        variant: 'default',
        action: { event: { name: 'trigger_rsi' } },
      },
      { id: 'btn_rsi_text', component: 'Text', text: '触发外环 RSI 演化评估 (Dev/Prot)' },

      // Scene Switcher Card
      { id: 'ctrl_card_scene', component: 'Card', child: 'scene_col' },
      {
        id: 'scene_col',
        component: 'Column',
        align: 'stretch',
        children: ['scene_picker', 'scene_desc'],
      },
      {
        id: 'scene_picker',
        component: 'ChoicePicker',
        label: '0. 切换场景 · 变电站1124 / 室内实景 / 驾驶 / Highlands / 3DGS',
        variant: 'mutuallyExclusive',
        displayStyle: 'chips',
        value: { '@path': '/config/sceneId' },
        options: Object.values(SCENE_PROFILES).map((s) => ({
          label: s.shortName,
          value: s.id,
        })),
      },
      { id: 'scene_desc', component: 'Text', text: { '@path': '/ui/sceneDesc' }, variant: 'caption' },

      // Robot Platform Card
      { id: 'ctrl_card_robot', component: 'Card', child: 'robot_col' },
      {
        id: 'robot_col',
        component: 'Column',
        align: 'stretch',
        children: ['robot_picker', 'robot_desc'],
      },
      {
        id: 'robot_picker',
        component: 'ChoicePicker',
        label: '1. 切换机器人平台',
        variant: 'mutuallyExclusive',
        displayStyle: 'chips',
        value: { '@path': '/config/robotId' },
        options: Object.values(ROBOT_PROFILES).map((r) => ({
          label: r.shortName,
          value: r.id,
        })),
      },
      { id: 'robot_desc', component: 'Text', text: { '@path': '/ui/robotDesc' }, variant: 'caption' },

      // SLAM Scheme Card
      { id: 'ctrl_card_slam', component: 'Card', child: 'slam_col' },
      {
        id: 'slam_col',
        component: 'Column',
        align: 'stretch',
        children: ['slam_picker', 'slam_desc'],
      },
      {
        id: 'slam_picker',
        component: 'ChoicePicker',
        label: '2. 切换 SLAM 定位前端',
        variant: 'mutuallyExclusive',
        displayStyle: 'chips',
        value: { '@path': '/config/slamId' },
        options: Object.values(SLAM_PROFILES).map((s) => ({
          label: s.shortName,
          value: s.id,
        })),
      },
      { id: 'slam_desc', component: 'Text', text: { '@path': '/ui/slamDesc' }, variant: 'caption' },

      // Mapping Scheme Card
      { id: 'ctrl_card_mapping', component: 'Card', child: 'mapping_col' },
      {
        id: 'mapping_col',
        component: 'Column',
        align: 'stretch',
        children: ['mapping_picker', 'mapping_desc'],
      },
      {
        id: 'mapping_picker',
        component: 'ChoicePicker',
        label: '3. 切换建图与记忆表征',
        variant: 'mutuallyExclusive',
        displayStyle: 'chips',
        value: { '@path': '/config/mappingId' },
        options: Object.values(MAPPING_PROFILES).map((m) => ({
          label: m.shortName,
          value: m.id,
        })),
      },
      {
        id: 'mapping_desc',
        component: 'Text',
        text: { '@path': '/ui/mappingDesc' },
        variant: 'caption',
      },

      // Optional Pluggable Underlying Modules Card
      { id: 'ctrl_card_rsi_nav', component: 'Card', child: 'rsi_nav_col' },
      {
        id: 'rsi_nav_col',
        component: 'Column',
        align: 'stretch',
        children: [
          'rsi_nav_title',
          'chk_rsi_nav_enabled',
          'rsi_nav_picker',
          'controller_picker',
          'policy_source_picker',
          'mech_title',
          'chk_mech_regime',
          'chk_mech_cegis',
          'chk_mech_stat_trav',
          'chk_mech_symbolic',
          'chk_mech_survey',
          'chk_mech_replan',
          'ref_title',
          'chk_isaac45_ref',
          'rsi_nav_desc',
        ],
      },
      {
        id: 'rsi_nav_title',
        component: 'Text',
        text: '4. 可选择底层模块编排 (FieldHarness / 经典控制器)',
        variant: 'caption',
      },
      {
        id: 'chk_rsi_nav_enabled',
        component: 'CheckBox',
        label: '启用底层导航内核 (关闭回退基线 A*)',
        value: { '@path': '/config/rsiNavEnabled' },
      },
      {
        id: 'rsi_nav_picker',
        component: 'ChoicePicker',
        label: '快捷架构预设',
        variant: 'mutuallyExclusive',
        displayStyle: 'chips',
        value: { '@path': '/config/rsiNavModuleId' },
        options: Object.values(RSI_NAV_PROFILES).map((m) => ({
          label: m.shortName,
          value: m.id,
        })),
      },
      {
        id: 'controller_picker',
        component: 'ChoicePicker',
        label: '4a. 局部规划/控制底层模块',
        variant: 'mutuallyExclusive',
        displayStyle: 'chips',
        value: { '@path': '/config/controllerId' },
        options: Object.values(CONTROLLER_PROFILES).map((c) => ({
          label: c.shortName,
          value: c.id,
        })),
      },
      {
        id: 'policy_source_picker',
        component: 'ChoicePicker',
        label: '4b. 守卫与外环策略源',
        variant: 'mutuallyExclusive',
        displayStyle: 'chips',
        value: { '@path': '/config/policySource' },
        options: [
          { label: 'TS 演示模板 (非演化)', value: 'ts_demo_template' },
          { label: 'Python 导出演化 (step6_v2)', value: 'python_export' },
        ],
      },
      {
        id: 'mech_title',
        component: 'Text',
        text: '4c. FieldHarness 底层子机制独立开关',
        variant: 'caption',
      },
      {
        id: 'chk_mech_regime',
        component: 'CheckBox',
        label: 'Regime 4态在线路由 (open/tight/detour/dropout)',
        value: { '@path': '/config/mechRegimeRouter' },
      },
      {
        id: 'chk_mech_cegis',
        component: 'CheckBox',
        label: 'CEGIS 反例安全修复与谱系回溯',
        value: { '@path': '/config/mechCegisRepair' },
      },
      {
        id: 'chk_mech_stat_trav',
        component: 'CheckBox',
        label: '统计可通行下界门控 (Stat-Trav)',
        value: { '@path': '/config/mechStatTravGate' },
      },
      {
        id: 'chk_mech_symbolic',
        component: 'CheckBox',
        label: 'Symbolic Guard 56 符号守卫规则',
        value: { '@path': '/config/mechSymbolicRules' },
      },
      {
        id: 'chk_mech_survey',
        component: 'CheckBox',
        label: '扩展前瞻与密集采样 (Extended Survey)',
        value: { '@path': '/config/mechExtendedSurvey' },
      },
      {
        id: 'chk_mech_replan',
        component: 'CheckBox',
        label: '受阻触发 A* 绕障重规划 (Bypass Replan)',
        value: { '@path': '/config/mechBypassReplan' },
      },
      {
        id: 'ref_title',
        component: 'Text',
        text: '4d. 物理与闭环验证对照层',
        variant: 'caption',
      },
      {
        id: 'chk_isaac45_ref',
        component: 'CheckBox',
        label: 'Isaac Sim 4.5 GPU 闭环对照层 (PhysX 基准)',
        value: { '@path': '/config/isaac45RefEnabled' },
      },
      {
        id: 'rsi_nav_desc',
        component: 'Text',
        text: { '@path': '/ui/rsiNavDesc' },
        variant: 'caption',
      },

      // Route Card
      { id: 'ctrl_card_route', component: 'Card', child: 'route_col' },
      {
        id: 'route_col',
        component: 'Column',
        align: 'stretch',
        children: ['split_picker', 'route_picker'],
      },
      {
        id: 'split_picker',
        component: 'ChoicePicker',
        label: '5. 当前场景基准集划分',
        variant: 'mutuallyExclusive',
        displayStyle: 'chips',
        value: { '@path': '/config/routeSplit' },
        options: [
          { label: `开发集 dev (${splits.dev.length})`, value: 'dev' },
          { label: `保护集 protection (${splits.protection.length})`, value: 'protection' },
          { label: `盲测集 confirm (${splits.confirm.length})`, value: 'confirm' },
        ],
      },
      {
        id: 'route_picker',
        component: 'ChoicePicker',
        label: '任务起终点路径',
        variant: 'mutuallyExclusive',
        displayStyle: 'chips',
        value: { '@path': '/config/routeId' },
        options: this.routeOptionsForSplit(split),
      },

      // Fault Injection & Speed Card
      { id: 'ctrl_card_faults', component: 'Card', child: 'faults_col' },
      {
        id: 'faults_col',
        component: 'Column',
        align: 'stretch',
        children: ['faults_title', 'chk_latency', 'chk_dynamic', 'speed_slider'],
      },
      { id: 'faults_title', component: 'Text', text: '6. 工况扰动注入与仿真倍速', variant: 'caption' },
      {
        id: 'chk_latency',
        component: 'CheckBox',
        label: '注入异步延迟 + 0.06m 测距噪声 (R2)',
        value: { '@path': '/config/asyncLatencyNoise' },
      },
      {
        id: 'chk_dynamic',
        component: 'CheckBox',
        label: '注入动态障碍物 + CoReMem 记忆触发 (R3)',
        value: { '@path': '/config/dynamicObstacles' },
      },
      {
        id: 'speed_slider',
        component: 'Slider',
        label: '仿真倍速',
        min: 0.5,
        max: 4.0,
        steps: 7,
        value: { '@path': '/config/speedMultiplier' },
      },
    ];
  }

  private bootstrapSurfaces(): void {
    const cfg = this.engine.getConfig();
    const sceneMeta = SCENE_PROFILES[cfg.sceneId];
    const robot = ROBOT_PROFILES[cfg.robotId];
    const slam = SLAM_PROFILES[cfg.slamId];
    const mapping = MAPPING_PROFILES[cfg.mappingId];
    const rsiNavModuleId: RsiNavModuleId = cfg.rsiNavModuleId ?? 'regime_cegis_54d';
    const rsiNav = RSI_NAV_PROFILES[rsiNavModuleId];
    const effectiveMods = this.engine.getEffectiveUnderlyingModules();
    const rsiNavEnabled =
      Boolean(cfg.rsiNavEnabled) && effectiveMods.controllerId !== 'baseline_astar';

    this.emitToProcessor([
      {
        version: '1.0',
        createSurface: {
          surfaceId: 'control-surface',
          catalogId: WILD_SIM_CATALOG_ID,
        },
      },
      {
        version: '1.0',
        updateComponents: {
          surfaceId: 'control-surface',
          components: this.buildControlComponents(this.activeSplit),
        },
      },
      {
        version: '1.0',
        updateDataModel: {
          surfaceId: 'control-surface',
          path: '/',
          value: {
            config: {
              sceneId: [cfg.sceneId],
              robotId: [cfg.robotId],
              slamId: [cfg.slamId],
              mappingId: [cfg.mappingId],
              rsiNavEnabled,
              rsiNavModuleId: [rsiNavModuleId],
              controllerId: [effectiveMods.controllerId],
              policySource: [effectiveMods.policySource],
              mechRegimeRouter: effectiveMods.mechanisms.regimeRouter,
              mechCegisRepair: effectiveMods.mechanisms.cegisRepair,
              mechStatTravGate: effectiveMods.mechanisms.statTravGate,
              mechSymbolicRules: effectiveMods.mechanisms.symbolicRules,
              mechExtendedSurvey: effectiveMods.mechanisms.extendedSurvey,
              mechBypassReplan: effectiveMods.mechanisms.bypassReplan,
              isaac45RefEnabled: effectiveMods.isaac45RefEnabled,
              routeSplit: [this.activeSplit],
              routeId: [cfg.routeId],
              asyncLatencyNoise: cfg.asyncLatencyNoise,
              dynamicObstacles: cfg.dynamicObstacles,
              speedMultiplier: cfg.speedMultiplier,
            },
            ui: {
              runButtonLabel: '开始 RSI 导航',
              sceneDesc: sceneMeta.description,
              robotDesc: `${robot.locomotion} | ${robot.sensors}`,
              slamDesc: `${slam.modality} | 基准 ATE ~${slam.baselineAteM}m`,
              mappingDesc: mapping.description,
              rsiNavDesc: rsiNavEnabled
                ? `${rsiNav.tier} | ${rsiNav.description}`
                : '已关闭 RSI 底层模块 · 当前回退至标准坡度 A* 基线导航 (勾选上方或点选内核即启用)',
            },
          },
        },
      },
      {
        version: '1.0',
        createSurface: {
          surfaceId: 'viewport-surface',
          catalogId: WILD_SIM_CATALOG_ID,
        },
      },
      {
        version: '1.0',
        updateComponents: {
          surfaceId: 'viewport-surface',
          components: [
            {
              id: 'root',
              component: 'WildTerrainViewport',
              sceneId: { '@path': '/sim/sceneId' },
              robotId: { '@path': '/sim/robotId' },
              slamId: { '@path': '/sim/slamId' },
              mappingId: { '@path': '/sim/mappingId' },
              rsiNavEnabled: { '@path': '/sim/rsiNavEnabled' },
              rsiNavModuleId: { '@path': '/sim/rsiNavModuleId' },
              routeId: { '@path': '/sim/routeId' },
              simStatus: { '@path': '/sim/status' },
              outcome: { '@path': '/sim/outcome' },
              contactEventCount: { '@path': '/sim/contactEventCount' },
              maxPenetrationM: { '@path': '/sim/maxPenetrationM' },
              cameraMode: { '@path': '/sim/cameraMode' },
              activePolicyVersion: { '@path': '/sim/activePolicyVersion' },
              statusMessage: { '@path': '/sim/statusMessage' },
            },
          ],
        },
      },
      {
        version: '1.0',
        createSurface: {
          surfaceId: 'telemetry-surface',
          catalogId: WILD_SIM_CATALOG_ID,
        },
      },
      {
        version: '1.0',
        updateComponents: {
          surfaceId: 'telemetry-surface',
          components: [
            {
              id: 'root',
              component: 'RsiTelemetryPanel',
              ateM: { '@path': '/telemetry/ateM' },
              rpeM: { '@path': '/telemetry/rpeM' },
              spl: { '@path': '/telemetry/spl' },
              remainingDistM: { '@path': '/telemetry/remainingDistM' },
              currentSlopeDeg: { '@path': '/telemetry/currentSlopeDeg' },
              groundClearanceM: { '@path': '/telemetry/groundClearanceM' },
              validScanPct: { '@path': '/telemetry/validScanPct' },
              reviewCount: { '@path': '/telemetry/reviewCount' },
              gateBlockCount: { '@path': '/telemetry/gateBlockCount' },
              collisionCount: { '@path': '/telemetry/collisionCount' },
              contactEventCount: { '@path': '/telemetry/contactEventCount' },
              maxPenetrationM: { '@path': '/telemetry/maxPenetrationM' },
              outcome: { '@path': '/telemetry/outcome' },
              memoryWrittenCount: { '@path': '/telemetry/memoryWrittenCount' },
              memoryProtectedCount: { '@path': '/telemetry/memoryProtectedCount' },
              memoryRevokedCount: { '@path': '/telemetry/memoryRevokedCount' },
              activePolicyVersion: { '@path': '/telemetry/activePolicyVersion' },
              statusMessage: { '@path': '/telemetry/statusMessage' },
              historyJson: { '@path': '/telemetry/historyJson' },
              ledgerJson: { '@path': '/telemetry/ledgerJson' },
              rsiNavStateJson: { '@path': '/telemetry/rsiNavStateJson' },
              currentSceneId: { '@path': '/telemetry/currentSceneId' },
              isaac45RefEnabled: { '@path': '/telemetry/isaac45RefEnabled' },
              isaac45Json: { '@path': '/telemetry/isaac45Json' },
              campaignsJson: { '@path': '/telemetry/campaignsJson' },
              onTriggerRsi: { event: { name: 'trigger_rsi' } },
            },
          ],
        },
      },
      {
        version: '1.0',
        createSurface: {
          surfaceId: 'protocol-surface',
          catalogId: WILD_SIM_CATALOG_ID,
        },
      },
      {
        version: '1.0',
        updateComponents: {
          surfaceId: 'protocol-surface',
          components: [
            {
              id: 'root',
              component: 'ProtocolInspector',
              messageCount: { '@path': '/protocol/messageCount' },
              lastEventName: { '@path': '/protocol/lastEventName' },
              messagesJson: { '@path': '/protocol/messagesJson' },
            },
          ],
        },
      },
    ]);
  }

  private attachControlSubscriptions(): void {
    const surface = this.processor.getSurface('control-surface');
    if (!surface) return;
    const dm = surface.dataModel;

    const watch = (path: string, handler: (val: unknown) => void) => {
      const sub = dm.subscribe(path, (val) => {
        if (this.suppressControlSync || val === undefined) return;
        handler(val);
      });
      this.subs.push(sub);
    };

    watch('/config/sceneId', (val) => {
      const id = Array.isArray(val) ? (val[0] as SceneId) : (val as SceneId);
      if (!id || !SCENE_PROFILES[id] || id === this.terrain.sceneId) return;
      const mySeq = ++this.sceneLoadSeq;
      const targetMeta = SCENE_PROFILES[id];
      this.engine.pause();
      this.engine.getSnapshot().statusMessage = `正在加载 ${targetMeta.name} 物理资产与实景网格...`;
      this.syncAllSurfaces(false);
      simRuntimeStore.emitFrame();

      loadSceneTerrain(id)
        .then((nextTerrain) => {
          if (mySeq !== this.sceneLoadSeq) return;
          this.terrain = nextTerrain;
          simRuntimeStore.terrain = nextTerrain;
          this.activeSplit = 'dev';
          this.engine.switchTerrain(nextTerrain);
          const firstRoute = nextTerrain.tasks.splits.dev[0];

          this.recordEvent('RENDERER -> AGENT', 'switchScene', { sceneId: id });
          this.suppressControlSync = true;
          this.emitToProcessor([
            {
              version: '1.0',
              updateComponents: {
                surfaceId: 'control-surface',
                components: this.buildControlComponents('dev'),
              },
            },
            {
              version: '1.0',
              updateDataModel: {
                surfaceId: 'control-surface',
                path: '/config/routeSplit',
                value: ['dev'],
              },
            },
            {
              version: '1.0',
              updateDataModel: {
                surfaceId: 'control-surface',
                path: '/config/routeId',
                value: firstRoute ? [firstRoute.route_id] : ['dev_00'],
              },
            },
          ]);
          this.suppressControlSync = false;
          this.syncAllSurfaces(true);
          simRuntimeStore.emitFrame();
        })
        .catch((err) => {
          console.error('Failed to switch scene:', err);
          this.engine.getSnapshot().statusMessage = `切换场景 ${targetMeta.shortName} 失败: ${
            err instanceof Error ? err.message : String(err)
          }`;
          this.syncAllSurfaces(false);
          simRuntimeStore.emitFrame();
        });
    });

    watch('/config/robotId', (val) => {
      const id = Array.isArray(val) ? (val[0] as RobotId) : (val as RobotId);
      if (!id || !ROBOT_PROFILES[id]) return;
      this.engine.updateConfig({ robotId: id });
      this.recordEvent('RENDERER -> AGENT', 'switchRobot', { robotId: id });
      this.syncAllSurfaces(true);
      simRuntimeStore.emitFrame();
    });

    watch('/config/slamId', (val) => {
      const id = Array.isArray(val) ? (val[0] as SlamId) : (val as SlamId);
      if (!id || !SLAM_PROFILES[id]) return;
      this.engine.updateConfig({ slamId: id });
      this.recordEvent('RENDERER -> AGENT', 'switchSlam', { slamId: id });
      this.syncAllSurfaces(true);
      simRuntimeStore.emitFrame();
    });

    watch('/config/mappingId', (val) => {
      const id = Array.isArray(val) ? (val[0] as MappingId) : (val as MappingId);
      if (!id || !MAPPING_PROFILES[id]) return;
      this.engine.updateConfig({ mappingId: id });
      this.recordEvent('RENDERER -> AGENT', 'switchMapping', { mappingId: id });
      this.syncAllSurfaces(true);
      simRuntimeStore.emitFrame();
    });

    watch('/config/rsiNavEnabled', (val) => {
      const enabled = Boolean(val);
      const mods = this.engine.getEffectiveUnderlyingModules();
      if (enabled && mods.controllerId === 'baseline_astar') {
        mods.controllerId = 'auto';
        this.engine.updateConfig({ rsiNavEnabled: true, underlyingModules: mods });
        this.syncUnderlyingControlModel(true);
      } else {
        this.engine.updateConfig({ rsiNavEnabled: enabled });
      }
      this.recordEvent('RENDERER -> AGENT', 'toggleRsiNav', { enabled });
      this.syncAllSurfaces(true);
      simRuntimeStore.emitFrame();
    });

    watch('/config/rsiNavModuleId', (val) => {
      const id = Array.isArray(val) ? (val[0] as RsiNavModuleId) : (val as RsiNavModuleId);
      if (!id || !RSI_NAV_PROFILES[id]) return;
      const prevMods = this.engine.getEffectiveUnderlyingModules();
      this.engine.updateConfig({
        rsiNavModuleId: id,
        rsiNavEnabled: true,
        underlyingModules: {
          controllerId: 'auto',
          policySource: prevMods.policySource,
          mechanisms: getDefaultMechanismsForModule(id),
          isaac45RefEnabled: prevMods.isaac45RefEnabled,
        },
      });
      this.syncUnderlyingControlModel(true);
      this.recordEvent('RENDERER -> AGENT', 'switchRsiNavModule', {
        rsiNavModuleId: id,
        rsiNavEnabled: true,
      });
      this.syncAllSurfaces(true);
      simRuntimeStore.emitFrame();
    });

    watch('/config/controllerId', (val) => {
      const id = Array.isArray(val) ? (val[0] as LocalControllerId) : (val as LocalControllerId);
      if (!id || !CONTROLLER_PROFILES[id]) return;
      const mods = this.engine.getEffectiveUnderlyingModules();
      mods.controllerId = id;
      const nextEnabled = id !== 'baseline_astar';
      this.engine.updateConfig({ rsiNavEnabled: nextEnabled, underlyingModules: mods });
      this.syncUnderlyingControlModel(true);
      this.recordEvent('RENDERER -> AGENT', 'switchController', {
        controllerId: id,
        rsiNavEnabled: nextEnabled,
      });
      this.syncAllSurfaces(true);
      simRuntimeStore.emitFrame();
    });

    watch('/config/policySource', (val) => {
      const src = Array.isArray(val) ? (val[0] as PolicySourceId) : (val as PolicySourceId);
      if (src !== 'ts_demo_template' && src !== 'python_export') return;
      if (src === 'ts_demo_template') {
        this.engine.resetToTsTemplatePolicy();
        this.syncUnderlyingControlModel(true);
        this.recordEvent('RENDERER -> AGENT', 'switchPolicySource', { policySource: src });
        this.syncAllSurfaces(true);
        simRuntimeStore.emitFrame();
        return;
      }

      const applyPython = (pkg: ExportedPythonPolicy, fromEffect: boolean) => {
        this.engine.loadExportedPythonPolicy(pkg);
        this.syncUnderlyingControlModel(fromEffect);
        this.recordEvent('RENDERER -> AGENT', 'switchPolicySource', {
          policySource: 'python_export',
          policyHash: pkg.policy_hash,
        });
        this.syncAllSurfaces(true);
        simRuntimeStore.emitFrame();
      };

      if (this.exportedPythonPolicy) {
        applyPython(this.exportedPythonPolicy, true);
        return;
      }

      if (typeof fetch !== 'function') {
        this.syncUnderlyingControlModel(true);
        return;
      }

      void fetch('/assets/policies/step6_v2_evolved.json', { cache: 'no-store' })
        .then(async (res) => {
          if (!res.ok) throw new Error(`HTTP ${res.status}`);
          const pkg = (await res.json()) as ExportedPythonPolicy;
          validateExportedPolicyContract(pkg, { allowSyntheticExample: false });
          if (this.disposed) return;
          this.exportedPythonPolicy = pkg;
          applyPython(pkg, false);
        })
        .catch((err) => {
          if (this.disposed) return;
          this.engine.getSnapshot().statusMessage = `加载 Python 导出策略失败: ${
            err instanceof Error ? err.message : String(err)
          }`;
          this.syncUnderlyingControlModel(false);
          this.syncAllSurfaces(false);
          simRuntimeStore.emitFrame();
        });
    });

    const mechWatchers: Array<{ path: string; key: keyof RsiMechanismFlags }> = [
      { path: '/config/mechRegimeRouter', key: 'regimeRouter' },
      { path: '/config/mechCegisRepair', key: 'cegisRepair' },
      { path: '/config/mechStatTravGate', key: 'statTravGate' },
      { path: '/config/mechSymbolicRules', key: 'symbolicRules' },
      { path: '/config/mechExtendedSurvey', key: 'extendedSurvey' },
      { path: '/config/mechBypassReplan', key: 'bypassReplan' },
    ];
    for (const { path, key } of mechWatchers) {
      watch(path, (val) => {
        const enabled = Boolean(val);
        const mods = this.engine.getEffectiveUnderlyingModules();
        mods.mechanisms[key] = enabled;
        this.engine.updateConfig({ underlyingModules: mods });
        this.recordEvent('RENDERER -> AGENT', 'toggleMechanism', { mechanism: key, enabled });
        this.syncAllSurfaces(true);
        simRuntimeStore.emitFrame();
      });
    }

    watch('/config/isaac45RefEnabled', (val) => {
      const enabled = Boolean(val);
      const mods = this.engine.getEffectiveUnderlyingModules();
      mods.isaac45RefEnabled = enabled;
      this.engine.updateConfig({ underlyingModules: mods });
      this.recordEvent('RENDERER -> AGENT', 'toggleIsaac45Ref', { enabled });
      this.syncAllSurfaces(true);
      simRuntimeStore.emitFrame();
    });

    watch('/config/routeSplit', (val) => {
      const split = (Array.isArray(val) ? val[0] : val) as SplitKey;
      if (!split || split === this.activeSplit) return;
      this.activeSplit = split;
      const firstRoute = this.terrain.tasks.splits[split]?.[0];
      if (firstRoute) {
        this.engine.updateConfig({ routeId: firstRoute.route_id, customGoal: null });
      }
      this.recordEvent('RENDERER -> AGENT', 'switchSplit', { split });
      this.suppressControlSync = true;
      this.emitToProcessor([
        {
          version: '1.0',
          updateComponents: {
            surfaceId: 'control-surface',
            components: this.buildControlComponents(split),
          },
        },
        {
          version: '1.0',
          updateDataModel: {
            surfaceId: 'control-surface',
            path: '/config/routeId',
            value: firstRoute ? [firstRoute.route_id] : ['dev_00'],
          },
        },
      ]);
      this.suppressControlSync = false;
      this.syncAllSurfaces(true);
      simRuntimeStore.emitFrame();
    });

    watch('/config/routeId', (val) => {
      const routeId = Array.isArray(val) ? (val[0] as string) : (val as string);
      if (!routeId || routeId === this.engine.getConfig().routeId) return;
      this.engine.updateConfig({ routeId, customGoal: null });
      this.recordEvent('RENDERER -> AGENT', 'switchRoute', { routeId });
      this.syncAllSurfaces(true);
      simRuntimeStore.emitFrame();
    });

    watch('/config/asyncLatencyNoise', (val) => {
      const enabled = Boolean(val);
      this.engine.updateConfig({ asyncLatencyNoise: enabled });
      this.recordEvent('RENDERER -> AGENT', 'toggleLatencyNoise', { enabled });
      this.syncAllSurfaces(true);
      simRuntimeStore.emitFrame();
    });

    watch('/config/dynamicObstacles', (val) => {
      const enabled = Boolean(val);
      this.engine.updateConfig({ dynamicObstacles: enabled });
      this.recordEvent('RENDERER -> AGENT', 'toggleDynamicObstacles', { enabled });
      this.syncAllSurfaces(true);
      simRuntimeStore.emitFrame();
    });

    watch('/config/speedMultiplier', (val) => {
      const speed = Number(val);
      if (!Number.isFinite(speed)) return;
      this.engine.updateConfig({ speedMultiplier: speed });
      this.recordEvent('RENDERER -> AGENT', 'setSpeed', { speed });
      this.syncProtocolSurface();
    });
  }

  private handleAction(action: ActionPayload): void {
    this.recordEvent('RENDERER -> AGENT', `action:${action.name}`, action);

    if (action.name === 'toggle_run') {
      const status = this.engine.getSnapshot().status;
      if (status === 'running') {
        this.engine.pause();
      } else {
        this.engine.start();
      }
      this.syncAllSurfaces(true);
      simRuntimeStore.emitFrame();
    } else if (action.name === 'reset_sim') {
      this.engine.resetSimulation();
      this.syncAllSurfaces(true);
      simRuntimeStore.emitFrame();
    } else if (action.name === 'trigger_rsi') {
      this.engine.triggerRsiGeneration();
      this.syncAllSurfaces(true);
      simRuntimeStore.emitFrame();
    } else if (action.name === 'load_training_limits') {
      const engine=this.engine;
      const id=engine.getConfig().sceneId;
      void fetch('/assets/policies/gen2_training.json',{cache:'no-store'}).then(async res=>{
        if(!res.ok)throw new Error(String(res.status));
        const pkg=await res.json() as ExportedPythonPolicy;
        if(this.disposed||this.engine!==engine||id!==engine.getConfig().sceneId)return;
        engine.loadExportedPythonPolicy(pkg);
        this.syncUnderlyingControlModel(true);
        this.recordEvent('RENDERER -> AGENT','load_training_limits',{version:pkg.version,signature:pkg.signature_sha256});
        this.syncAllSurfaces(true);
        simRuntimeStore.emitFrame();
      }).catch(err=>{
        if(this.disposed||this.engine!==engine)return;
        engine.getSnapshot().statusMessage='训练配置加载失败 '+String(err);
        this.syncAllSurfaces(false);
        simRuntimeStore.emitFrame();
      });
    } else if (action.name === 'load_python_policy') {
      if (this.exportedPythonPolicy) {
        this.loadPythonPolicyPackage(this.exportedPythonPolicy);
      } else if (typeof fetch === 'function') {
        void fetch('/assets/policies/step6_v2_evolved.json', { cache: 'no-store' })
          .then(async (res) => {
            if (!res.ok) throw new Error(`HTTP ${res.status}`);
            const pkg = (await res.json()) as ExportedPythonPolicy;
            if (!this.disposed) this.loadPythonPolicyPackage(pkg);
          })
          .catch((err) => {
            if (this.disposed) return;
            this.engine.getSnapshot().statusMessage = `加载 Python 演化策略失败: ${
              err instanceof Error ? err.message : String(err)
            }`;
            this.syncAllSurfaces(false);
            simRuntimeStore.emitFrame();
          });
      }
    } else if (action.name === 'use_ts_demo_mode') {
      this.revertToTsDemoMode();
    }
  }

  public loadPythonPolicyPackage(
    pkg: ExportedPythonPolicy,
    options?: { allowSyntheticExample?: boolean }
  ): void {
    this.engine.loadExportedPythonPolicy(pkg, options);
    this.exportedPythonPolicy = pkg;
    this.syncUnderlyingControlModel(true);
    this.recordEvent('RENDERER -> AGENT', 'loadPythonPolicyPackage', {
      policySource: 'python_export',
      artifactKind: pkg.artifact_kind ?? 'evolved_policy',
      policyHash: pkg.policy_hash,
      parentHash: pkg.parent_hash ?? null,
    });
    this.syncAllSurfaces(true);
    simRuntimeStore.emitFrame();
  }

  public revertToTsDemoMode(): void {
    this.engine.resetToTsTemplatePolicy();
    this.syncUnderlyingControlModel(true);
    this.recordEvent('RENDERER -> AGENT', 'revertToTsDemoMode', {
      policySource: 'ts_demo_template',
    });
    this.syncAllSurfaces(true);
    simRuntimeStore.emitFrame();
  }

  private syncProtocolSurface(): void {
    this.processor.processMessages([
      {
        version: '1.0',
        updateDataModel: {
          surfaceId: 'protocol-surface',
          path: '/',
          value: {
            protocol: {
              messageCount: this.totalMsgCount,
              lastEventName: this.lastEventName,
              messagesJson: JSON.stringify(this.protocolLogs),
            },
          },
        },
      },
    ] as never);
  }

  public syncAllSurfaces(logTick = false): void {
    const cfg = this.engine.getConfig();
    const snap = this.engine.getSnapshot();
    const sceneMeta = SCENE_PROFILES[cfg.sceneId];
    const robot = ROBOT_PROFILES[cfg.robotId];
    const slam = SLAM_PROFILES[cfg.slamId];
    const mapping = MAPPING_PROFILES[cfg.mappingId];
    const rsiNavModuleId: RsiNavModuleId = cfg.rsiNavModuleId ?? 'regime_cegis_54d';
    const rsiNav = RSI_NAV_PROFILES[rsiNavModuleId];
    const effectiveMods = this.engine.getEffectiveUnderlyingModules();
    const rsiNavEnabled =
      Boolean(cfg.rsiNavEnabled) && effectiveMods.controllerId !== 'baseline_astar';
    const activeMechCount = Object.values(effectiveMods.mechanisms).filter(Boolean).length;
    const ctrlLabel =
      effectiveMods.controllerId === 'auto'
        ? `自动 (${formatBackendLabel(snap.rsiNavState.activeBackend)})`
        : CONTROLLER_PROFILES[effectiveMods.controllerId].shortName;
    const policyLabel =
      effectiveMods.policySource === 'python_export'
        ? snap.rsiNavState.exportedPolicyMeta?.isSyntheticExample
          ? 'Python 示例策略'
          : snap.rsiNavState.exportedPolicyMeta?.signatureVerified
            ? 'Python 导出演化策略 (摘要已核验)'
            : 'Python 导出策略'
        : 'TS 演示模板 (非 Python 演化)';
    const shortHash = snap.rsiNavState.policyHash ? ` #${snap.rsiNavState.policyHash.slice(0, 8)}` : '';

    const runButtonLabel =
      snap.status === 'running'
        ? '暂停导航'
        : snap.status === 'arrived'
          ? snap.outcome === 'arrived_with_contact'
            ? '接触后重跑 RSI 导航'
            : '重新开始 RSI 导航'
          : snap.status === 'stopped_blocked'
            ? '受阻后重试导航'
            : '开始 RSI 导航';

    this.suppressControlSync = true;
    try {
      this.processor.processMessages([
        {
          version: '1.0',
          updateDataModel: {
            surfaceId: 'control-surface',
            path: '/ui',
            value: {
              runButtonLabel,
              sceneDesc: sceneMeta.description,
              robotDesc: `${robot.locomotion} | ${robot.sensors}`,
              slamDesc: `${slam.modality} | 基准 ATE ~${slam.baselineAteM}m`,
              mappingDesc: mapping.description,
              rsiNavDesc: rsiNavEnabled
                ? `执行器: ${ctrlLabel} | 策略源: ${policyLabel}${shortHash} | 已开启 ${activeMechCount}/6 子机制 | Isaac4.5 对照: ${effectiveMods.isaac45RefEnabled ? '开' : '关'} · ${rsiNav.description}`
                : `已关闭底层控制器 (${ctrlLabel}) · 回退至标准坡度 A* 基线 · Isaac4.5 对照: ${effectiveMods.isaac45RefEnabled ? '开' : '关'}`,
            },
          },
        },
      ] as never);
    } finally {
      this.suppressControlSync = false;
    }

    const batch: Record<string, unknown>[] = [
      {
        version: '1.0',
        updateDataModel: {
          surfaceId: 'viewport-surface',
          path: '/sim',
          value: {
            sceneId: cfg.sceneId,
            robotId: cfg.robotId,
            slamId: cfg.slamId,
            mappingId: cfg.mappingId,
            rsiNavEnabled,
            rsiNavModuleId,
            routeId: cfg.routeId,
            status: snap.status,
            outcome: snap.outcome,
            contactEventCount: snap.contactEventCount,
            maxPenetrationM: snap.maxPenetrationM,
            cameraMode: cfg.cameraMode,
            activePolicyVersion: snap.activePolicyVersion,
            statusMessage: snap.statusMessage,
          },
        },
      },
      {
        version: '1.0',
        updateDataModel: {
          surfaceId: 'telemetry-surface',
          path: '/telemetry',
          value: {
            ateM: snap.ateM,
            rpeM: snap.rpeM,
            spl: snap.spl,
            remainingDistM: snap.remainingDistM,
            currentSlopeDeg: snap.currentSlopeDeg,
            groundClearanceM: snap.groundClearanceM,
            validScanPct: snap.validScanPct,
            reviewCount: snap.reviewCount,
            gateBlockCount: snap.gateBlockCount,
            collisionCount: snap.collisionCount,
            contactEventCount: snap.contactEventCount,
            maxPenetrationM: snap.maxPenetrationM,
            outcome: snap.outcome,
            memoryWrittenCount: snap.memoryWrittenCount,
            memoryProtectedCount: snap.memoryProtectedCount,
            memoryRevokedCount: snap.memoryRevokedCount,
            activePolicyVersion: snap.activePolicyVersion,
            statusMessage: snap.statusMessage,
            historyJson: JSON.stringify(snap.telemetryHistory),
            ledgerJson: JSON.stringify(snap.rsiLedger),
            rsiNavStateJson: JSON.stringify({
              ...snap.rsiNavState,
              arcPreview: undefined,
            }),
            currentSceneId: cfg.sceneId,
            isaac45RefEnabled: effectiveMods.isaac45RefEnabled,
            isaac45Json: JSON.stringify(this.isaac45Summary),
            campaignsJson: JSON.stringify(this.campaignsList),
          },
        },
      },
    ];

    this.emitToProcessor(batch, logTick);
    this.syncProtocolSurface();
  }

  public observeRunningFrame(): void {
    if (this.disposed || !simRuntimeStore.inMotionWatchEnabled) return;
    const snap = this.engine.getSnapshot();

    // Detect simulation reset
    if (snap.simTimeSec < this.lastObsSimTime || snap.stepCount <= 1) {
      this.lastObsSimTime = snap.simTimeSec;
      this.lastObsGateBlocks = snap.gateBlockCount;
      this.lastObsContacts = snap.contactEventCount;
      this.progressAnchorTime = snap.simTimeSec;
      this.progressAnchorDist = snap.remainingDistM;
      this.lastTerminalOutcomeKey = '';
      return;
    }
    this.lastObsSimTime = snap.simTimeSec;

    const nowMs = Date.now();
    const cooldownOk = nowMs - this.lastAnomalyWallMs >= 8000;

    let detected: {
      kind: InMotionAnomalyKind;
      severity: 'warn' | 'critical';
      summary: string;
    } | null = null;

    const termKey = `${snap.outcome}:${snap.stepCount}`;
    if (
      (snap.outcome === 'stopped_blocked' ||
        snap.outcome === 'timeout' ||
        snap.outcome === 'arrived_with_contact') &&
      termKey !== this.lastTerminalOutcomeKey
    ) {
      this.lastTerminalOutcomeKey = termKey;
      detected = {
        kind: 'episode_failure',
        severity: 'critical',
        summary:
          snap.outcome === 'stopped_blocked'
            ? `行进受阻终止 (gateBlocks=${snap.gateBlockCount}, 剩余 ${snap.remainingDistM.toFixed(1)}m)`
            : snap.outcome === 'timeout'
              ? `任务超时未达目标 (耗时 ${snap.simTimeSec.toFixed(1)}s, 剩余 ${snap.remainingDistM.toFixed(1)}m)`
              : `带接触到达目标 (接触 ${snap.contactEventCount} 次, 最大穿透 ${snap.maxPenetrationM.toFixed(3)}m)`,
      };
    } else if (cooldownOk && snap.status === 'running') {
      if (snap.contactEventCount > this.lastObsContacts || snap.inContact) {
        detected = {
          kind: 'contact_risk',
          severity: 'critical',
          summary: `行进中发生物理接触/擦碰 (累计 ${snap.contactEventCount} 次 · 离地 ${snap.groundClearanceM.toFixed(2)}m · ${snap.rsiNavState.regime})`,
        };
      } else if (snap.gateBlockCount - this.lastObsGateBlocks >= 2) {
        detected = {
          kind: 'gate_block',
          severity: 'warn',
          summary: `安全门控连续拦截 (+${snap.gateBlockCount - this.lastObsGateBlocks} 次 · 自由半径 ${snap.rsiNavState.freeRadiusM.toFixed(2)}m · ${snap.rsiNavState.regime})`,
        };
      } else if (
        snap.simTimeSec - this.progressAnchorTime >= 3.2 &&
        this.progressAnchorDist - snap.remainingDistM < 0.35 &&
        snap.remainingDistM > 1.5
      ) {
        detected = {
          kind: 'stall',
          severity: 'warn',
          summary: `行进停滞 (${(snap.simTimeSec - this.progressAnchorTime).toFixed(1)}s 仅推进 ${(this.progressAnchorDist - snap.remainingDistM).toFixed(2)}m · 速度 ${snap.velocityMps.toFixed(2)}m/s)`,
        };
        this.progressAnchorTime = snap.simTimeSec;
        this.progressAnchorDist = snap.remainingDistM;
      } else if (snap.ateM >= 0.65 && snap.simTimeSec > 2.0) {
        detected = {
          kind: 'slam_drift',
          severity: 'warn',
          summary: `定位漂移偏高 (ATE ${snap.ateM.toFixed(2)}m · RPE ${snap.rpeM.toFixed(2)}m)`,
        };
      } else if (snap.validScanPct <= 68 && snap.simTimeSec > 2.0) {
        detected = {
          kind: 'scan_drop',
          severity: 'warn',
          summary: `感知有效扫描率跌落 (${snap.validScanPct.toFixed(1)}% · 统计通行下界 ${snap.rsiNavState.travLowerBound.toFixed(2)})`,
        };
      } else if (snap.currentSlopeDeg >= 27 && snap.velocityMps > 0.2) {
        detected = {
          kind: 'steep_slope',
          severity: 'warn',
          summary: `高坡度行进风险 (坡度 ${snap.currentSlopeDeg.toFixed(1)}° · 速度 ${snap.velocityMps.toFixed(2)}m/s)`,
        };
      }
    }

    if (this.progressAnchorDist - snap.remainingDistM >= 0.6) {
      this.progressAnchorTime = snap.simTimeSec;
      this.progressAnchorDist = snap.remainingDistM;
    }

    if (!detected) return;

    this.lastObsGateBlocks = snap.gateBlockCount;
    this.lastObsContacts = snap.contactEventCount;
    this.lastAnomalyWallMs = nowMs;

    const shouldAutoEvolve =
      simRuntimeStore.autoEvolveOnAnomaly && !simRuntimeStore.llmBusy;

    const event: InMotionAnomalyEvent = {
      id: `anom_${nowMs}_${snap.stepCount}`,
      timestamp: new Date().toLocaleTimeString('zh-CN', { hour12: false }),
      simTimeSec: Number(snap.simTimeSec.toFixed(2)),
      stepCount: snap.stepCount,
      severity: detected.severity,
      kind: detected.kind,
      summary: detected.summary,
      pose: [
        Number(snap.poseGt[0].toFixed(2)),
        Number(snap.poseGt[1].toFixed(2)),
        Number(snap.poseGt[2].toFixed(2)),
      ],
      triggeredLlm: shouldAutoEvolve,
      telemetry: {
        velocityMps: Number(snap.velocityMps.toFixed(2)),
        remainingDistM: Number(snap.remainingDistM.toFixed(2)),
        ateM: Number(snap.ateM.toFixed(3)),
        validScanPct: Number(snap.validScanPct.toFixed(1)),
        groundClearanceM: Number(snap.groundClearanceM.toFixed(3)),
        currentSlopeDeg: Number(snap.currentSlopeDeg.toFixed(1)),
        gateBlockCount: snap.gateBlockCount,
        contactEventCount: snap.contactEventCount,
        regime: snap.rsiNavState.regime,
      },
    };

    simRuntimeStore.recordLiveAnomaly(event);
    snap.statusMessage = `行进中发现问题: ${event.summary}`;
    this.recordEvent('RENDERER -> AGENT', 'in_motion_anomaly_detected', {
      kind: event.kind,
      severity: event.severity,
      simTimeSec: event.simTimeSec,
      summary: event.summary,
      triggeredLlm: shouldAutoEvolve,
    });
    this.syncAllSurfaces(false);

    if (shouldAutoEvolve) {
      void this.runLlmEvolutionRounds(simRuntimeStore.activeLlmConfig, 1, event);
    }
  }

  public async runLlmEvolutionRounds(
    config: LlmProposerConfig,
    rounds = 1,
    anomaly?: InMotionAnomalyEvent | null
  ): Promise<void> {
    if (simRuntimeStore.llmBusy || this.disposed) return;
    const total = Math.max(1, Math.min(8, Math.round(rounds)));
    simRuntimeStore.setLlmStatus({
      busy: true,
      error: null,
      progress: { current: 0, total },
      stage: anomaly
        ? `行进中触发诊断 [${anomaly.kind}] → 调用顶层 LLM (${config.model})…`
        : `准备顶层 LLM 演化 (${config.model})…`,
    });

    try {
      for (let i = 1; i <= total; i++) {
        if (this.disposed) break;
        const ctx = this.engine.buildLlmEvolutionContext();
        if (anomaly) {
          ctx.inMotionAnomaly = {
            kind: anomaly.kind,
            severity: anomaly.severity,
            simTimeSec: anomaly.simTimeSec,
            summary: anomaly.summary,
            pose: anomaly.pose,
            telemetry: anomaly.telemetry,
          };
        }
        simRuntimeStore.setLlmStatus({
          progress: { current: i, total },
          stage: anomaly
            ? `针对行进异常 (${anomaly.kind}) 请求 ${config.provider === 'mock' ? '离线 Mock' : config.model} 生成修复提案…`
            : `第 ${i}/${total} 代：请求顶层 LLM (${config.provider === 'mock' ? '离线 Mock' : config.model}) 生成诊断与提案…`,
        });

        const headers: Record<string, string> = { 'Content-Type': 'application/json' };
        if (config.apiKey.trim()) {
          headers['x-llm-api-key'] = config.apiKey.trim();
        }

        const resp = await fetch('/api/rsi/propose', {
          method: 'POST',
          headers,
          body: JSON.stringify({
            provider: config.provider,
            endpoint: config.endpoint,
            model: config.model,
            thinkingLevel: config.thinkingLevel,
            temperature: config.temperature,
            context: ctx,
          }),
        });

        const payload = (await resp.json()) as {
          ok?: boolean;
          error?: string;
          proposal?: LlmProposalInput;
          meta?: LlmProposalInput['meta'];
        };

        if (!resp.ok || !payload.ok || !payload.proposal) {
          throw new Error(payload.error || `LLM 代理请求失败 (HTTP ${resp.status})`);
        }

        if (this.disposed) break;
        simRuntimeStore.setLlmStatus({
          stage: `第 ${i}/${total} 代：Fail-Closed 校验通过，执行 Dev/Protection 双集闭环重放…`,
        });

        // Yield one frame so the UI renders the stage text before synchronous rollout
        await new Promise((r) => setTimeout(r, 20));
        if (this.disposed) break;

        const record = this.engine.evaluateLlmProposal({
          ...payload.proposal,
          meta: payload.meta,
        });

        this.recordEvent('AGENT -> RENDERER', 'llm_rsi_generation', {
          generation: record.generation,
          status: record.status,
          versionAfter: record.versionAfter,
          model: payload.meta?.model,
          devDeltaSpl: record.devDeltaSpl,
          protectionDeltaSpl: record.protectionDeltaSpl,
        });
        this.syncAllSurfaces(true);
        simRuntimeStore.emitFrame();

        simRuntimeStore.setLlmStatus({
          stage:
            record.status === 'PROMOTED'
              ? `第 ${i}/${total} 代晋升成功 → ${record.versionAfter}`
              : `第 ${i}/${total} 代被双集门拦截，已写入负向教训`,
        });
        if (i < total) {
          await new Promise((r) => setTimeout(r, 80));
        }
      }
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      simRuntimeStore.setLlmStatus({ error: msg, stage: `演化中止: ${msg}` });
      this.engine.getSnapshot().statusMessage = `顶层 LLM 演化出错: ${msg}`;
      this.syncAllSurfaces(false);
    } finally {
      simRuntimeStore.setLlmStatus({ busy: false, progress: null });
    }
  }

  public dispose(): void {
    this.disposed = true;
    simRuntimeStore.setApplyCampaignHandler(null);
    simRuntimeStore.setLlmEvolveHandler(null);
    simRuntimeStore.setCheckoutVersionHandler(null);
    simRuntimeStore.setSceneSwitchHandler(null);
    for (const s of this.subs) {
      s.unsubscribe();
    }
    this.subs = [];
    this.processor.dispose();
  }
}
