import { useState } from 'react';
import {
  AppBar,
  Box,
  Toolbar,
  Typography,
  Tabs,
  Tab,
  Container,
  Paper,
  Divider,
} from '@mui/material';
import MappingTab from '../MappingTab';
import NavigationTab from '../NavigationTab';
import TopologyAndTaskTab from '../TopologyAndTaskTab';
import VisualizationTab from '../VisualizationTab';
import CompositeTopologyTab from '../CompositeTopologyTab';
import GlobalStatusIndicator from '../GlobalStatusIndicator';

export default function AppLayout() {
  const [tabValue, setTabValue] = useState(0);
  const [mountedTabs, setMountedTabs] = useState<Set<number>>(() => new Set([0]));

  const handleTabChange = (_event: React.SyntheticEvent, newValue: number) => {
    setTabValue(newValue);
    setMountedTabs((current) => {
      const next = new Set(current);
      next.add(newValue);
      return next;
    });
  };

  return (
    <Box sx={{ display: 'flex', flexDirection: 'column', minHeight: '100dvh', minWidth: 0 }}>
      {/* Header */}
      <AppBar
        position="static"
        sx={{
          backgroundColor: '#1a2332',
          borderBottom: '1px solid rgba(255, 255, 255, 0.1)',
          boxShadow: '0 2px 8px rgba(0, 0, 0, 0.4)',
        }}
      >
        <Toolbar sx={{ gap: 1.5, flexWrap: 'wrap', py: 1.5, px: { xs: 2, sm: 3 } }}>
          <Box sx={{ display: 'flex', alignItems: 'center', gap: { xs: 0.5, sm: 2 }, flexGrow: 1, minWidth: 0, flexWrap: 'wrap' }}>
            <Typography
              variant="h6"
              sx={{
                fontWeight: 700,
                letterSpacing: '0.05em',
                color: '#2196f3',
              }}
            >
              linsu labs
            </Typography>
            <Divider orientation="vertical" flexItem sx={{ display: { xs: 'none', sm: 'block' }, borderColor: 'rgba(255, 255, 255, 0.2)' }} />
            <Typography
              variant="subtitle1"
              sx={{
                color: 'text.secondary',
                width: { xs: '100%', sm: 'auto' },
                fontSize: { xs: '0.8rem', sm: '1rem' },
                fontWeight: 400,
                letterSpacing: '0.02em',
              }}
            >
              SLAM 导航控制系统
            </Typography>
          </Box>
          <GlobalStatusIndicator />
        </Toolbar>
      </AppBar>

      {/* Tabs Navigation */}
      <Paper
        component="nav" aria-label="功能导航"
        sx={{
          backgroundColor: '#0f1821',
          borderBottom: '1px solid rgba(255, 255, 255, 0.08)',
        }}
        elevation={0}
      >
        <Container maxWidth="xl">
          <Tabs
            value={tabValue}
            onChange={handleTabChange}
            variant="scrollable"
            scrollButtons="auto"
            allowScrollButtonsMobile
            aria-label="机器人功能页签"
            sx={{
              '& .MuiTab-root': {
                minHeight: 56,
                textTransform: 'none',
                fontWeight: 500,
                fontSize: '0.9rem',
                color: 'text.secondary',
                letterSpacing: '0.02em',
                '&.Mui-selected': {
                  color: '#2196f3',
                  fontWeight: 600,
                },
              },
              '& .MuiTabs-indicator': {
                height: 3,
                backgroundColor: '#2196f3',
              },
            }}
          >
            <Tab id="workspace-tab-0" aria-controls="workspace-panel-0" label="建图/地图" />
            <Tab id="workspace-tab-1" aria-controls="workspace-panel-1" label="导航与重定位" />
            <Tab id="workspace-tab-2" aria-controls="workspace-panel-2" label="拓扑编辑" />
            <Tab id="workspace-tab-3" aria-controls="workspace-panel-3" label="复合拓扑" />
            <Tab id="workspace-tab-4" aria-controls="workspace-panel-4" label="诊断" />
          </Tabs>
        </Container>
      </Paper>

      {/* Main Content */}
      <Container
        maxWidth="xl"
        component="main"
        sx={{
          flex: 1, minWidth: 0,
          px: { xs: 2, sm: 3 },
          py: { xs: 2, md: 3 },
        }}
      >
        <Box role="tabpanel" id="workspace-panel-0" aria-labelledby="workspace-tab-0" hidden={tabValue !== 0} sx={{ minWidth: 0 }}>
          {mountedTabs.has(0) && <MappingTab active={tabValue === 0} />}
        </Box>
        <Box role="tabpanel" id="workspace-panel-1" aria-labelledby="workspace-tab-1" hidden={tabValue !== 1} sx={{ minWidth: 0 }}>
          {mountedTabs.has(1) && <NavigationTab active={tabValue === 1} />}
        </Box>
        <Box role="tabpanel" id="workspace-panel-2" aria-labelledby="workspace-tab-2" hidden={tabValue !== 2} sx={{ minWidth: 0 }}>
          {mountedTabs.has(2) && <TopologyAndTaskTab active={tabValue === 2} />}
        </Box>
        <Box role="tabpanel" id="workspace-panel-3" aria-labelledby="workspace-tab-3" hidden={tabValue !== 3} sx={{ minWidth: 0 }}>
          {mountedTabs.has(3) && <CompositeTopologyTab active={tabValue === 3} />}
        </Box>
        <Box role="tabpanel" id="workspace-panel-4" aria-labelledby="workspace-tab-4" hidden={tabValue !== 4} sx={{ minWidth: 0 }}>
          {mountedTabs.has(4) && <VisualizationTab active={tabValue === 4} />}
        </Box>
      </Container>

      {/* Footer */}
      <Box
        component="footer"
        sx={{
          py: 2,
          px: 2,
          backgroundColor: '#0f1821',
          borderTop: '1px solid rgba(255, 255, 255, 0.08)',
        }}
      >
        <Container maxWidth="xl">
          <Typography
            variant="body2"
            align="center"
            sx={{
              color: 'text.secondary',
              overflowWrap: 'anywhere',
              fontSize: '0.75rem',
            }}
          >
            当前站点：{window.location.host}
          </Typography>
        </Container>
      </Box>
    </Box>
  );
}
