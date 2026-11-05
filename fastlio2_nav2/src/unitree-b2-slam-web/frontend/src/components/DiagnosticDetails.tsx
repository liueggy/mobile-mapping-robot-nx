import { Typography } from '@mui/material';
import type { Feedback } from '../types';
export default function DiagnosticDetails({ feedback }: { feedback: Feedback }) {
  const diagnostic = feedback.details?.diagnostic as Record<string, unknown> | undefined;
  if (!diagnostic) { return null; }
  return <details style={{ marginTop: 8, minWidth: 0 }}>
    <summary style={{ cursor: 'pointer', paddingBlock: 8, overflowWrap: 'anywhere' }}>排查详情 · {String(diagnostic.code ?? '')}</summary>
    <Typography variant="body2">{String(diagnostic.hint ?? '')}</Typography>
    <Typography component="pre" variant="caption" sx={{ whiteSpace: 'pre-wrap', overflowWrap: 'anywhere', maxHeight: 320, boxSizing: 'border-box', overflow: 'auto', p: 1.5, backgroundColor: 'rgba(0,0,0,0.15)' }}>
      {JSON.stringify(diagnostic, null, 2)}
    </Typography>
  </details>;
}
