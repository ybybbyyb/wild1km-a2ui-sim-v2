import { StrictMode } from 'react';
import { createRoot } from 'react-dom/client';
import { injectBasicCatalogStyles } from '@a2ui/web_core/catalogs/basic/v1';
import App from './App';
import './styles/theme.css';
import './a2ui/components/highlandsGoal.css';

// Register A2UI 1.0 basic catalog global CSS tokens before mounting surfaces
injectBasicCatalogStyles();

createRoot(document.getElementById('root')!).render(
  <StrictMode>
    <App />
  </StrictMode>
);
