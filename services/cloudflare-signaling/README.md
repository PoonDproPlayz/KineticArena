# KineticArena signaling Worker

This Cloudflare Worker coordinates KineticArena's direct WebRTC multiplayer.
It creates six-hour, two-player rooms and forwards only WebRTC offer/answer and
ICE candidate messages. Fight snapshots and bot packages travel directly over
the encrypted WebRTC data channel between players; the Worker does not relay
game traffic or run MuJoCo.

## Deploy

From KineticArena, choose **Set up online service** in the Multiplayer window.
This opens the bundled deployment script in PowerShell. It installs Node.js LTS
through WinGet if needed, installs Wrangler, and opens Cloudflare login in your
browser. Create/sign in to a free account and approve the deployment. The Worker
is published to the account's `workers.dev` subdomain. This is a one-time
project-owner setup; players do not need Cloudflare accounts. The script saves
the service URL in `%APPDATA%\CombatSim\CombatSim\worker-url.txt`; `/health` should return
`{"service":"kineticarena-signaling","status":"ok"}`.

The service is designed for Cloudflare's Workers Free plan, which includes
SQLite-backed Durable Objects under daily request and storage quotas. Exceeding
the account's quotas can temporarily prevent room creation or signaling. See
[Cloudflare Durable Objects pricing](https://developers.cloudflare.com/durable-objects/platform/pricing/).

For local development, run `npm install`, then `npm run dev`.

## API outline

- `GET /health` returns service health.
- `POST /v1/rooms` creates a six-hour room and returns a private host token,
  an invite code containing the guest token, and the WebSocket signaling URL.
- `GET /v1/rooms/{roomId}/signal?role=host|guest` upgrades to a WebSocket. Pass
  the matching room token as the `kineticarena-auth.<token>` WebSocket
  subprotocol. Once both players are connected, each receives
  `{"type":"peer-ready"}`. The room forwards bounded
  `description`, `candidate`, `connected`, and `leave` JSON messages between
  the two peers.

The Worker limits room creation by source IP, permits one connection per role,
stores only token hashes, caps signaling payloads, and removes room state when
the room expires. Cloudflare's edge still processes connection metadata, and
the other player will learn the network candidates needed for direct
connectivity.

## Transport limits

The app uses Cloudflare's public STUN endpoint for direct UDP ICE connectivity.
There is no TURN relay in this free setup, so players behind restrictive NATs or
firewalls may fail to connect. In that case they need a TURN relay or a network
that allows direct UDP. The Worker only exchanges connection setup messages;
after a direct connection succeeds, bot bundles and physics data bypass it.

Account creation and Cloudflare's authorization/terms must be completed by the
account owner in the browser; the app cannot sign up or consent for them.
