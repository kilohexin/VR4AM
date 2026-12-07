type SocketLocation = Pick<Location, 'protocol' | 'host'>;

export function teleopEnvironment(pathname: string): 'select' | 'docker' | 'real' | null {
  const path = pathname.replace(/\/$/, '');
  if (path === '/teleop/docker') return 'docker';
  if (path === '/teleop/real') return 'real';
  return path === '/teleop' ? 'select' : null;
}

export function resolveTeleopSocketUrl(location: SocketLocation, configured?: string, prefix = '', explicitOperator = false): string {
  if (configured && !prefix) return configured;
  const protocol = location.protocol === 'https:' ? 'wss:' : 'ws:';
  const query = explicitOperator ? '?control=operator' : '';
  return `${protocol}//${location.host}${prefix}/ws/v1/teleop${query}`;
}
