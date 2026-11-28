#include "maze_memory.h"

static Node nodes[MAX_NODES];
static uint8_t count = 0;

void memReset() { count = 0; }
uint8_t memCount() { return count; }
Node& memNode(int8_t id) { return nodes[id]; }
int8_t memFind(int8_t id) { while (id >= 0 && nodes[id].alias >= 0) id = nodes[id].alias; return id; }
uint8_t memRootCount() { uint8_t n = 0; for (uint8_t i = 0; i < count; i++) if (nodes[i].alias < 0) n++; return n; }

uint8_t relToWorld(uint8_t hq, Dir rel) {
  static const uint8_t off[4] = { 0, 3, 1, 2 };            // F, L, R, B
  return (hq + off[rel]) & 3;
}

void fpToWorld(const Fingerprint& fp, uint8_t ws[4], uint8_t wd[4]) {
  for (uint8_t q = 0; q < 4; q++) { ws[q] = WS_UNKNOWN; wd[q] = 255; }
  for (uint8_t d = 0; d < DIR_COUNT; d++) { uint8_t q = relToWorld(fp.hq, (Dir)d); ws[q] = fp.st[d]; wd[q] = fp.dist[d]; }
}

int8_t memNewNode(const Fingerprint& fp, NodeType t) {
  if (count >= MAX_NODES) return -1;
  Node& n = nodes[count];
  n.fp = fp; n.visits = 0; n.type = t; n.chain = 0; n.alias = -1; n.hyp = -1; n.hypPrev = -1;
  for (uint8_t q = 0; q < 4; q++) { n.ex[q].status = EX_UNKNOWN; n.ex[q].to = TO_NONE; n.ex[q].corners = 0; n.ex[q].netQ = 0; }
  memInitExits(n);
  return (int8_t)count++;
}

void memInitExits(Node& n) {
  uint8_t ws[4], wd[4]; fpToWorld(n.fp, ws, wd);
  for (uint8_t q = 0; q < 4; q++) {
    if (n.ex[q].status != EX_UNKNOWN) continue;
    n.ex[q].status = ws[q] == WS_WALL ? EX_BLOCKED : (ws[q] == WS_OPEN ? EX_UNEXPLORED : EX_UNKNOWN);
  }
}

bool memReconcile(int8_t id, const Fingerprint& obs) {
  Node& n = nodes[memFind(id)]; uint8_t ws[4], wd[4]; fpToWorld(obs, ws, wd);
  bool ok = true;
  for (uint8_t q = 0; q < 4; q++) {
    ExitInfo& e = n.ex[q];
    if (ws[q] == WS_UNKNOWN) continue;
    if (e.status == EX_UNKNOWN) e.status = ws[q] == WS_WALL ? EX_BLOCKED : EX_UNEXPLORED;
    else if (e.status == EX_BLOCKED && ws[q] == WS_OPEN) ok = false;
    else if ((e.status == EX_UNEXPLORED || e.status == EX_EXPLORED) && ws[q] == WS_WALL) ok = false;
  }
  return ok;
}

bool memMergeMany(const int8_t* a, const int8_t* b, uint8_t n) {
  // Atomic: all pairs are merged together or none is. Aliases are set first so that exits which lead to
  // nodes that are themselves being merged compare as equal (needed for hypothesis chains).
  int8_t ra[8], rb[8]; bool did[8];
  if (n > 8) return false;
  for (uint8_t i = 0; i < n; i++) { ra[i] = memFind(a[i]); rb[i] = memFind(b[i]); did[i] = false; }
  for (uint8_t i = 0; i < n; i++) {
    if (memFind(ra[i]) == memFind(rb[i])) continue;
    int8_t x = memFind(ra[i]), y = memFind(rb[i]);
    nodes[x].alias = y; ra[i] = x; rb[i] = y; did[i] = true;
  }
  bool ok = true;
  for (uint8_t i = 0; i < n && ok; i++) {
    if (!did[i]) continue;
    const Node &A = nodes[ra[i]], &B = nodes[memFind(rb[i])];
    for (uint8_t q = 0; q < 4 && ok; q++) {
      const ExitInfo &x = A.ex[q], &y = B.ex[q];
      bool xo = x.status == EX_UNEXPLORED || x.status == EX_EXPLORED, yo = y.status == EX_UNEXPLORED || y.status == EX_EXPLORED;
      if ((x.status == EX_BLOCKED && yo) || (y.status == EX_BLOCKED && xo)) ok = false;
      else if (x.status == EX_EXPLORED && y.status == EX_EXPLORED && x.to >= 0 && y.to >= 0 && memFind(x.to) != memFind(y.to)) ok = false;
    }
  }
  if (!ok) { for (uint8_t i = 0; i < n; i++) if (did[i]) nodes[ra[i]].alias = -1; return false; }
  for (uint8_t i = 0; i < n; i++) {
    if (!did[i]) continue;
    Node& A = nodes[ra[i]]; Node& B = nodes[memFind(rb[i])];
    for (uint8_t q = 0; q < 4; q++) {
      const ExitInfo x = A.ex[q]; ExitInfo& y = B.ex[q];
      if (x.status == EX_EXPLORED) { if (y.status != EX_EXPLORED) y = x; else if (y.to < 0) y.to = x.to; }
      else if (y.status == EX_UNKNOWN) y.status = x.status;
    }
    B.visits += A.visits; A.hyp = -1; A.hypPrev = -1;
    if (B.hyp == ra[i]) B.hyp = -1;
  }
  return true;
}
bool memMerge(int8_t a, int8_t b) { return memMergeMany(&a, &b, 1); }

uint8_t memUnexploredCount(int8_t id) {
  Node& n = nodes[memFind(id)]; uint8_t c = 0;
  for (uint8_t q = 0; q < 4; q++) if (n.ex[q].status == EX_UNEXPLORED) c++;
  return c;
}

// Breadth-first search over explored edges to the nearest OTHER node that still has an unexplored exit.
int8_t memFirstHopToUnexplored(int8_t from, int8_t* target) {
  from = memFind(from);
  int8_t firstHop[MAX_NODES], queue[MAX_NODES]; bool seen[MAX_NODES];
  for (uint8_t i = 0; i < MAX_NODES; i++) { seen[i] = false; firstHop[i] = -1; }
  uint8_t qh = 0, qt = 0; queue[qt++] = from; seen[from] = true;
  while (qh < qt) {
    int8_t u = queue[qh++];
    if (u != from && memUnexploredCount(u) > 0) { if (target) *target = u; return firstHop[u]; }
    for (uint8_t q = 0; q < 4; q++) {
      const ExitInfo& e = nodes[u].ex[q];
      if (e.status != EX_EXPLORED || e.to < 0) continue;
      int8_t v = memFind(e.to);
      if (v < 0 || seen[v]) continue;
      seen[v] = true; firstHop[v] = (u == from) ? (int8_t)q : firstHop[u]; queue[qt++] = v;
    }
  }
  return -1;
}

void memDump() {
  static const char* sN[] = { "?", "X", "o", "E" };
  Serial.println(F("--- MAZE GRAPH ---"));
  for (uint8_t i = 0; i < count; i++) {
    const Node& n = nodes[i];
    Serial.print(F("node ")); Serial.print((int)i);
    if (n.alias >= 0) { Serial.print(F(" -> merged into ")); Serial.println((int)n.alias); continue; }
    Serial.print(n.type == NT_START ? F(" START") : (n.type == NT_DEAD_END ? F(" DEADEND") : (n.type == NT_CORNER ? F(" CORNER") : F(" JUNCTION"))));
    Serial.print(F(" visits=")); Serial.print((int)n.visits); Serial.print(F(" exits[N,E,S,W rel.start]="));
    for (uint8_t q = 0; q < 4; q++) {
      Serial.print(sN[n.ex[q].status]);
      if (n.ex[q].status == EX_EXPLORED && n.ex[q].to >= 0) { Serial.print('>'); Serial.print((int)memFind(n.ex[q].to)); }
      Serial.print(' ');
    }
    Serial.println();
  }
}
