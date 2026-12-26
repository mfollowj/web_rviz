import http from 'node:http';
import net from 'node:net';
import os from 'node:os';
import { defineConfig, type Plugin } from 'vite';
import react from '@vitejs/plugin-react';

interface DiscoveredRobot {
  ip: string;
  port: number;
  wsUrl: string;
  robot_id: string;
  ros_domain_id: number;
  has_lidar: boolean;
  has_vision: boolean;
  capabilities?: Record<string, boolean>;
}

function getCandidateSubnets(): string[] {
  const ifaces = os.networkInterfaces();
  const subnets = new Set<string>();
  for (const [name, list] of Object.entries(ifaces)) {
    if (!list) continue;
    const low = name.toLowerCase();
    // Skip virtual / loopback / VPN adapters so LAN/hotspot scan stays fast
    if (
      low.includes('vethernet') ||
      low.includes('wsl') ||
      low.includes('virtualbox') ||
      low.includes('vmware') ||
      low.includes('docker') ||
      low.includes('tailscale') ||
      low.includes('loopback')
    ) {
      continue;
    }
    for (const addr of list) {
      if (addr.family !== 'IPv4' || addr.internal) continue;
      if (
        addr.address.startsWith('127.') ||
        addr.address.startsWith('169.254.') ||
        addr.address.startsWith('100.') ||
        addr.address.startsWith('192.168.56.') ||
        addr.address.startsWith('172.25.')
      ) {
        continue;
      }
      const parts = addr.address.split('.');
      if (parts.length === 4) {
        subnets.add(`${parts[0]}.${parts[1]}.${parts[2]}`);
      }
    }
  }
  return Array.from(subnets);
}

function checkPortOpen(ip: string, port: number, timeoutMs: number): Promise<boolean> {
  return new Promise((resolve) => {
    const sock = new net.Socket();
    let done = false;
    const finish = (ok: boolean) => {
      if (done) return;
      done = true;
      sock.destroy();
      resolve(ok);
    };
    sock.setTimeout(timeoutMs);
    sock.once('connect', () => finish(true));
    sock.once('timeout', () => finish(false));
    sock.once('error', () => finish(false));
    sock.connect(port, ip);
  });
}

function fetchBridgeInfo(ip: string, port: number, timeoutMs = 600): Promise<DiscoveredRobot | null> {
  return new Promise((resolve) => {
    const req = http.get(
      { host: ip, port, path: '/info', timeout: timeoutMs },
      (res) => {
        if (res.statusCode !== 200) {
          res.resume();
          resolve(null);
          return;
        }
        let body = '';
        res.on('data', (chunk) => (body += chunk));
        res.on('end', () => {
          try {
            const d = JSON.parse(body);
            if (d && d.service === 'rviz2_web_bridge') {
              resolve({
                ip,
                port,
                wsUrl: `ws://${ip}:${port}`,
                robot_id: String(d.robot_id || ip),
                ros_domain_id: Number(d.ros_domain_id ?? 0),
                has_lidar: Boolean(d.has_lidar),
                has_vision: Boolean(d.has_vision),
                capabilities: d.capabilities && typeof d.capabilities === 'object' ? d.capabilities : undefined,
              });
              return;
            }
          } catch {
            // ignore non-bridge JSON
          }
          resolve(null);
        });
      }
    );
    req.on('timeout', () => {
      req.destroy();
      resolve(null);
    });
    req.on('error', () => resolve(null));
  });
}

async function discoverRobotsOnLan(port = 8765): Promise<{
  subnets: string[];
  robots: DiscoveredRobot[];
}> {
  const subnets = getCandidateSubnets();
  const ips: string[] = [];
  for (const sub of subnets) {
    for (let i = 1; i <= 254; i++) {
      ips.push(`${sub}.${i}`);
    }
  }

  // Concurrent TCP port probe (batches of 64 to avoid OS socket exhaustion)
  const openIps: string[] = [];
  const batchSize = 64;
  for (let i = 0; i < ips.length; i += batchSize) {
    const batch = ips.slice(i, i + batchSize);
    const results = await Promise.all(
      batch.map(async (ip) => ((await checkPortOpen(ip, port, 320)) ? ip : null))
    );
    for (const ip of results) {
      if (ip) openIps.push(ip);
    }
  }

  // Query /info on every open 8765 host to identify real rviz2_web_bridge robots
  const infos = await Promise.all(openIps.map((ip) => fetchBridgeInfo(ip, port, 700)));
  const robots = infos.filter((x): x is DiscoveredRobot => x !== null);

  // Sort: live LiDAR first, then live vision, then robot_id
  robots.sort((a, b) => {
    if (a.has_lidar !== b.has_lidar) return a.has_lidar ? -1 : 1;
    if (a.has_vision !== b.has_vision) return a.has_vision ? -1 : 1;
    return a.robot_id.localeCompare(b.robot_id);
  });

  return { subnets, robots };
}

function lanDiscoveryPlugin(): Plugin {
  const attach = (middlewares: any) => {
    middlewares.use('/api/discover', async (_req: any, res: any) => {
      try {
        const result = await discoverRobotsOnLan(8765);
        res.setHeader('Content-Type', 'application/json');
        res.end(JSON.stringify(result));
      } catch (err) {
        res.statusCode = 500;
        res.setHeader('Content-Type', 'application/json');
        res.end(JSON.stringify({ error: String(err), subnets: [], robots: [] }));
      }
    });
  };

  return {
    name: 'rviz2-lan-discovery',
    configureServer(server) {
      attach(server.middlewares);
    },
    configurePreviewServer(server) {
      attach(server.middlewares);
    },
  };
}

export default defineConfig({
  plugins: [react(), lanDiscoveryPlugin()],
  server: {
    port: 5173,
    host: true,
  },
  preview: {
    port: 5173,
    host: true,
  },
});
