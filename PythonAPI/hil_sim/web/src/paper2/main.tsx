// Entry of the Paper 2 results page (paper2.html, served at /paper2).
// Paper 2 結果ページの入口
import { StrictMode } from 'react'
import { createRoot } from 'react-dom/client'
import '../index.css'
import { LangProvider } from '@/lib/i18n'
import ResultsPage from '@/views/paper2/ResultsPage'

createRoot(document.getElementById('root')!).render(
  <StrictMode>
    <LangProvider>
      <ResultsPage />
    </LangProvider>
  </StrictMode>,
)
