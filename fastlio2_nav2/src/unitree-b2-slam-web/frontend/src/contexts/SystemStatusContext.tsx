/* eslint-disable react-refresh/only-export-components */
import { createContext, useContext, useState, useEffect, useCallback, useRef } from 'react';
import type { ReactNode } from 'react';
import { statusAPI } from '../services/api';
import type { SystemStatus } from '../types';

interface SystemStatusContextType {
  systemStatus: SystemStatus | null;
  loading: boolean;
  lastUpdatedAt: number | null;
  error: string | null;
  refetch: () => Promise<void>;
}

const SystemStatusContext = createContext<SystemStatusContextType | undefined>(undefined);

export function SystemStatusProvider({ children }: { children: ReactNode }) {
  const [systemStatus, setSystemStatus] = useState<SystemStatus | null>(null);
  const [lastUpdatedAt, setLastUpdatedAt] = useState<number | null>(null);
  const [loading, setLoading] = useState(false);
  const [error, setError] = useState<string | null>(null);

  const controllerRef = useRef<AbortController | null>(null);
  const inFlightRef = useRef<Promise<void> | null>(null);
  const fetchStatus = useCallback((): Promise<void> => {
    if (inFlightRef.current) { return inFlightRef.current; }
    const controller = controllerRef.current;
    if (!controller || controller.signal.aborted) { return Promise.resolve(); }
    const request = (async () => {
    try {
      setLoading(true);
      const response = await statusAPI.getStatus(controller.signal);
      if (!controller.signal.aborted) { setSystemStatus(response.data); setLastUpdatedAt(Date.now()); setError(null); }
    } catch (err) {
      if (controller.signal.aborted) { return; }
      setError(err instanceof Error ? err.message : 'Failed to fetch status');
    } finally {
      if (!controller.signal.aborted) { setLoading(false); }
    }
    })();
    inFlightRef.current = request;
    void request.finally(() => {
      if (inFlightRef.current === request) { inFlightRef.current = null; }
    });
    return request;
  }, []);

  useEffect(() => {
    const controller = new AbortController();
    controllerRef.current = controller;
    inFlightRef.current = null;
    let timer: ReturnType<typeof setTimeout>;
    const poll = async () => {
      await fetchStatus();
      if (!controller.signal.aborted) { timer = setTimeout(poll, 2000); }
    };
    void poll();
    return () => { controller.abort(); clearTimeout(timer); };

  }, [fetchStatus]);

  return (
    <SystemStatusContext.Provider
      value={{
        systemStatus,
        lastUpdatedAt,
        loading,
        error,
        refetch: fetchStatus,
      }}
    >
      {children}
    </SystemStatusContext.Provider>
  );
}

export function useSystemStatus() {
  const context = useContext(SystemStatusContext);
  if (context === undefined) {
    throw new Error('useSystemStatus must be used within a SystemStatusProvider');
  }
  return context;
}
