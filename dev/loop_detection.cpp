#include "loop_detection.h"

// ------------------------------------------------------------------ similarity
// Compare slot i of A with slot (i+rot) of B in the WORLD frame.
//  * the blocked/open pattern must agree on every slot that both sides measured (hard gate)
//  * wall distances only matter where BOTH are walls, and differences up to FP_DIST_FREE_CM are ignored
//    because the stopping position varies; open directions are never compared by distance
static float compareAtRot(const uint8_t* wsA, const uint8_t* wdA, const uint8_t* wsB, const uint8_t* wdB, uint8_t rot) {
  uint8_t comparable = 0, unknownPairs = 0, wallPairs = 0; float closeness = 0;
  for (uint8_t i = 0; i < 4; i++) {
    uint8_t j = (i + rot) & 3;
    bool ka = wsA[i] != WS_UNKNOWN, kb = wsB[j] != WS_UNKNOWN;
    if (!ka || !kb) { unknownPairs++; continue; }
    comparable++;
    if (wsA[i] != wsB[j]) return 0.0f;
    if (wsA[i] == WS_WALL && wdA[i] != 255 && wdB[j] != 255) {
      wallPairs++;
      float diff = fabsf((float)wdA[i] - (float)wdB[j]);
      float c = 1.0f - (diff - FP_DIST_FREE_CM) / (FP_DIST_TOL_CM - FP_DIST_FREE_CM);
      closeness += c > 1 ? 1 : (c < 0 ? 0 : c);
    }
  }
  if (comparable < FP_MIN_COMPARABLE) return 0.0f;
  float dist = wallPairs ? closeness / wallPairs : 1.0f;
  float s = FP_W_PATTERN + FP_W_DIST * dist - FP_UNKNOWN_PENALTY * unknownPairs;
  return s < 0 ? 0 : s;
}

MatchResult fpCompare(const Fingerprint& a, const Fingerprint& b, bool hc) {
  uint8_t wsA[4], wdA[4], wsB[4], wdB[4];
  fpToWorld(a, wsA, wdA); fpToWorld(b, wsB, wdB);
  MatchResult r; r.score = -1; r.second = -1; r.rot = 0;
  for (uint8_t rot = 0; rot < 4; rot++) {
    float s = compareAtRot(wsA, wdA, wsB, wdB, rot);
    if (s > 0 && rot != 0) s = hc ? 0.0f : s - FP_ROT_PENALTY_UNSURE;   // rotated match = the two headings disagree:
                                                                        // impossible if the gyro heading is trusted
    if (s > r.score) { r.second = r.score; r.score = s; r.rot = rot; }
    else if (s > r.second) r.second = s;
  }
  if (r.score < 0) r.score = 0;
  if (r.second < 0) r.second = 0;
  return r;
}

// ------------------------------------------------------------------ topology rule
bool arrivalTopologyOk(int8_t cand, int8_t prev, uint8_t backQ, float netRot) {
  cand = memFind(cand); prev = memFind(prev);
  const ExitInfo& be = memNode(cand).ex[backQ];
  if (be.status == EX_BLOCKED) return false;                          // we just walked in through it
  if (be.status == EX_EXPLORED) {                                      // already used: must lead back to where we came from
    if (be.to < 0 || memFind(be.to) != prev) return false;
  }
  if (cand == prev && fabsf(netRot) < SELF_LOOP_MIN_ROT_DEG) return false;   // an edge back to its own node must wind around
  return true;
}

IdentifyResult identifyNode(const Fingerprint& obs, int8_t prev, bool hc, float netRot) {
  IdentifyResult res; res.cls = MATCH_NONE; res.node = -1; res.score = 0; res.rot = 0; res.second = 0; res.candidates = 0;
  uint8_t backQ = (obs.hq + 2) & 3;
  float best = -1, second = -1; int8_t bestId = -1; uint8_t bestRot = 0;
  for (uint8_t i = 0; i < memCount(); i++) {
    if (memNode(i).alias >= 0) continue;
    MatchResult m = fpCompare(memNode(i).fp, obs, hc);
    if (m.score < FP_POSSIBLE_THRESH) continue;
    if (!arrivalTopologyOk(i, prev, backQ, netRot)) continue;
    res.candidates++;
    if (m.score > best) { second = best; best = m.score; bestId = i; bestRot = m.rot; }
    else if (m.score > second) second = m.score;
  }
  if (bestId < 0) return res;
  res.node = bestId; res.score = best; res.rot = bestRot; res.second = second < 0 ? 0 : second;
  bool unique = (second < 0) || (best - second >= FP_AMBIG_MARGIN);
  // STRONG needs every one of: strong score, unique among topologically possible nodes,
  // trusted heading, and no rotation between the two frames.
  res.cls = (best >= FP_MATCH_THRESH && unique && hc && bestRot == 0) ? MATCH_STRONG : MATCH_POSSIBLE;
  return res;
}

// ------------------------------------------------------------------ route history
struct RouteStep { int8_t from, to; uint8_t q; };
static RouteStep hist[ROUTE_HISTORY_LEN];
static uint8_t histN = 0;

void loopHistoryReset() { histN = 0; }
void loopHistoryAdd(int8_t from, uint8_t q, int8_t to) {
  if (histN == ROUTE_HISTORY_LEN) { for (uint8_t i = 1; i < histN; i++) hist[i - 1] = hist[i]; histN--; }
  hist[histN].from = memFind(from); hist[histN].q = q; hist[histN].to = memFind(to); histN++;
}
bool loopHistoryRepeated() {
  if (histN < 2 * ROUTE_REPEAT_LEN) return false;
  uint8_t L = ROUTE_REPEAT_LEN, tail = histN - L;
  for (int s = tail - 1; s >= 0; s--) {                                // earlier occurrence of the same block?
    bool same = true;
    for (uint8_t k = 0; k < L && same; k++) {
      const RouteStep &a = hist[s + k], &b = hist[tail + k];
      same = memFind(a.from) == memFind(b.from) && a.q == b.q && memFind(a.to) == memFind(b.to);
    }
    if (same) return true;
  }
  return false;
}
