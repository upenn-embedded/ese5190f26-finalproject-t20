/*
 * robotLink.ts - send one task packet to the robot through the laptop relay.
 *
 * firmware/tools/relay.py runs on the laptop that holds the robot's USB serial port. The app POSTs
 * {"packet": "@TASK,...*CCCC"} (the line without its newline) to ${EXPO_PUBLIC_RELAY_URL}/task, and the relay answers
 * with the robot's reply: {"result": "ACK", "sequence": n}, {"result": "NAK"} or {"result": "TIMEOUT"}. A packet the
 * relay refuses gets HTTP 400 with {"error": "..."}. Each request carries EXPO_PUBLIC_RELAY_TOKEN in X-Relay-Token, which
 * must match the relay's RELAY_TOKEN or the answer is HTTP 401. Receiving a packet never makes the robot move.
 */

export type RobotReply = { result: 'ACK' | 'NAK' | 'TIMEOUT' | 'ERROR'; sequence?: number; detail?: string };

/** The relay waits 2 s for the robot by default, so 5 s covers that plus the network. */
export const SEND_TIMEOUT_MS = 5000;

/** The relay's address from EXPO_PUBLIC_RELAY_URL without a trailing slash, or null when it is not set. */
export function relayUrl(): string | null {
  // Expo inlines EXPO_PUBLIC_ variables only when they are read exactly like this.
  const value = process.env.EXPO_PUBLIC_RELAY_URL;
  const trimmed = (value ?? '').trim().replace(/\/+$/, '');
  return trimmed ? trimmed : null;
}

/** Sends one packet line and reports what the robot answered. Never throws. */
export async function sendTask(packetLine: string): Promise<RobotReply> {
  const base = relayUrl();
  if (!base) return { result: 'ERROR', detail: 'EXPO_PUBLIC_RELAY_URL is not set.' };
  const controller = new AbortController();
  const timer = setTimeout(() => controller.abort(), SEND_TIMEOUT_MS);
  try {
    const response = await fetch(`${base}/task`, {
      method: 'POST',
      headers: {
        'Content-Type': 'application/json',
        // Read exactly like this so Expo inlines it. The relay refuses a POST without the right token.
        'X-Relay-Token': process.env.EXPO_PUBLIC_RELAY_TOKEN ?? '',
      },
      body: JSON.stringify({ packet: packetLine }),
      signal: controller.signal,
    });
    const body = parseJson(await response.text());
    if (!response.ok) return { result: 'ERROR', detail: relayError(body) ?? `The relay answered with HTTP status ${response.status}.` };
    return readReply(body);
  } catch (error) {
    if (controller.signal.aborted) return { result: 'TIMEOUT', detail: `The relay at ${base} did not answer within ${SEND_TIMEOUT_MS / 1000} s.` };
    const reason = error instanceof Error ? error.message : String(error);
    return { result: 'ERROR', detail: `Could not reach the relay at ${base} (${reason}).` };
  } finally {
    clearTimeout(timer);
  }
}

function parseJson(text: string): unknown {
  try {
    return JSON.parse(text);
  } catch {
    return null;
  }
}

function relayError(body: unknown): string | null {
  if (!body || typeof body !== 'object') return null;
  const error = (body as { error?: unknown }).error;
  return typeof error === 'string' ? `The relay answered: ${error}` : null;
}

function readReply(body: unknown): RobotReply {
  if (body && typeof body === 'object') {
    const { result, sequence } = body as { result?: unknown; sequence?: unknown };
    if (result === 'ACK' && typeof sequence === 'number' && Number.isInteger(sequence)) return { result: 'ACK', sequence };
    if (result === 'NAK') return { result: 'NAK' };
    if (result === 'TIMEOUT') return { result: 'TIMEOUT', detail: 'The robot did not answer the relay in time.' };
  }
  return { result: 'ERROR', detail: 'The relay sent an answer the app does not understand.' };
}
