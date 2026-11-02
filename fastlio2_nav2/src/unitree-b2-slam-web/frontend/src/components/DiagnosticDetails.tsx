import { Typography } from '@mui/material';
import type { Feedback } from '../types';
export default function DiagnosticDetails({ feedback }: { feedback: Feedback }) {
  const diagnostic = feedback.details?.diagnostic as Record<string, unknown> | undefined;
  if (!diagnostic) { return null; }
  return <details style={{ marginTop: 8 }}>
    <summary>排查详情 · {String(diagnostic.code ?? '')}</summary>
    <Typography variant="body2">{String(diagnostic.hint ?? '')}</Typography>
    <Typography component="pre" variant="caption" sx={{ whiteSpace: 'pre-wrap', overflowWrap: 'anywhere' }}>
      {JSON.stringify(diagnostic, null, 2)}
    </Typography>
  </details>;
}
