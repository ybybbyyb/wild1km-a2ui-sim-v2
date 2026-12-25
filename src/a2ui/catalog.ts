import type { ReactCatalogComponent } from '@a2ui/react';
import { basicCatalog } from '@a2ui/web_core/catalogs/basic/v1';
import { ProtocolInspector } from './components/ProtocolInspector';
import { RsiTelemetryPanel } from './components/RsiTelemetryPanel';
import { WildTerrainViewport } from './components/WildTerrainViewport';

export const WILD_SIM_CATALOG_ID = 'https://wild1km.local/catalogs/rsi-sim/v1.json';

export const wildSimCatalog = basicCatalog.derive<ReactCatalogComponent>({
  catalogId: WILD_SIM_CATALOG_ID,
  components: [
    ...Array.from(basicCatalog.components.keys()),
    WildTerrainViewport,
    RsiTelemetryPanel,
    ProtocolInspector,
  ],
});
