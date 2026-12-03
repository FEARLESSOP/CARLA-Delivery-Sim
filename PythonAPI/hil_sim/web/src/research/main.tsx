// Entry of the research page (research.html, served at /research): run, compare and export every
// paper study. ?study=<id> preselects a study, ?mock=1 uses mock data (web/DEV.md).
// 研究ページの入口（/research）。?study= で研究を選択、?mock=1 で模擬データ。
import { StrictMode } from 'react'
import { createRoot } from 'react-dom/client'
import '../index.css'
import { LangProvider } from '@/lib/i18n'
import ResearchPage from '@/views/research/ResearchPage'

createRoot(document.getElementById('root')!).render(
  <StrictMode>
    <LangProvider>
      <ResearchPage />
    </LangProvider>
  </StrictMode>,
)
