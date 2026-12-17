---
title: KineticArena Multiplayer
description: 'Host combat robot simulator practice matches on a local network or connect over the internet using direct WebRTC peer-to-peer networking.'
---

# Multiplayer practice matches

Two KineticArena players can load their own configured Fusion bots and fight in
one shared MuJoCo simulation. The host runs the physics; the joining player
sends controls and receives physics snapshots. Each player drives with W/A/S/D
and Space.

## Internet match setup

The project owner deploys the free Cloudflare signaling Worker once. Players do
not need Cloudflare accounts or a separate networking app.

1. Open **Multiplayer** and choose **Internet · direct P2P**.
2. The owner chooses **Set up online service**, signs in to Cloudflare in the
   browser, and approves the Worker deployment.
3. Return to KineticArena and choose **Reload** beside the Worker URL if it did
   not fill in automatically.
4. The host chooses **Create online match** and shares the displayed invite code
   privately. The code contains the room access secret and session key.
5. The other player pastes that code into **Paste online invite code**, then
   chooses **Join online match**. The code includes the Worker address, so the
   joining player does not have to deploy the service or enter its URL.

Both players need a bot loaded from a local Fusion manifest before starting.
The room invite expires after six hours. Share it privately; it includes the
room access token and session encryption key. End/reset the match to return to
the original configured bots.

The Worker uses Cloudflare Durable Objects on the Workers Free plan. Free usage
has daily request and storage quotas; if the account exceeds them, room setup or
signaling can stop until the quota resets. See [Cloudflare's Durable Objects
pricing and limits](https://developers.cloudflare.com/durable-objects/platform/pricing/).

## What goes over the internet

The Cloudflare Worker forwards only the short connection negotiation messages.
After ICE finds a direct route, the encrypted WebRTC data channel carries the
bot packages, controls, and physics snapshots directly between the players.
The Worker does not run the simulation or relay the fight traffic.

The current setup uses free STUN for direct UDP connectivity and has no TURN
relay. It avoids router port forwarding when the networks allow direct
connectivity, but it cannot connect every network pair. Strict NAT or
carrier-grade NAT, VPNs, and firewalls that block UDP can prevent a direct route.
If setup times out with a direct-route error, try another network such as a
home connection or phone hotspot. A TURN relay would be needed for broader
network coverage and may cost money.

## Local network match

1. Open **Multiplayer** and choose **Local network**.
2. The host keeps the default TCP port `29811`, enters a session key, then
   chooses **Host match**.
3. Share the host's local IPv4 address, port, and session key. In PowerShell,
   `ipconfig` shows the active Wi-Fi or Ethernet address.
4. The guest enters the same address, port, and key, then chooses **Join match**.
5. If Windows asks, allow KineticArena through the firewall on private networks.

## Testing

LAN testing can run two KineticArena windows on one computer. Host in one, then
join `127.0.0.1` on the other using the same key and port.

For an internet test, use two computers on separate networks, such as home
Wi-Fi and a phone hotspot. Hosting and joining from the same PC does not test
whether two independent NATs can connect.

## Privacy and limits

Session data uses an AES-GCM application key and WebRTC's encrypted transport.
The host receives the joining player's bot package to build a matching model;
the guest receives the host's package. Geometry is loaded into memory rather
than extracted, but this is not a guarantee of CAD secrecy or anti-cheat. A
determined peer could inspect geometry from process memory or the rendered bot.

The host is authoritative for physics. There is no host migration or TURN
fallback. If a direct online connection cannot be established, use LAN or a
network that allows direct UDP connectivity.
