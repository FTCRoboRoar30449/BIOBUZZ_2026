# Detailed knowledge graph

3309 nodes and 11070 directed edges combine the original Graphify code graph with 228 semantic concepts/326 relationships from 11 fully read source documents (3486 lines), file provenance and session evidence links.

Open [index.html](index.html) locally for an offline interactive search/filter/neighbor explorer. Data is embedded, no CDN or server required. Start on semantic concepts; choose Code to search AST symbols. Select a result to inspect status, rationale, evidence and pinned source URL. A neighborhood view is capped for readability; JSON retains every node/edge. Source file nodes bridge code and documents without inventing call relationships.

Files: [merged graph JSON](deep-graph.json), [semantic-only JSON](semantic-graph.json), [GraphML](deep-graph.graphml), [concept index](CONCEPT-INDEX.md), [extraction fragments](fragments), [validation/coverage](VALIDATION.json). The original Graphify graph/report/HTML live separately under ../graphify-out. Its older build tag is preserved; the refresh reported no source differences. See ../evidence/snapshot.json.

EXTRACTED means explicit in a source document or code graph, **not hardware acceptance**. INFERRED edges carry confidence. Historical settings, excluded trials, offline candidates and unresolved blockers remain distinct. Relationship details such as depends_on are normalized to Graphify conceptually_related_to while preserving relationship_detail. Coverage counts validate complete readings of the listed documents; this is not a claim to have interpreted every image, CAD file or source-code line. Actual binaries omitted from this handoff are inventoried under ../evidence.

Current authority is ../handoff/CURRENT-STATUS.md. Historical document headers can conflict with later operator decisions. Read temporal/status attributes and source dates before acting. Semantic fragments are source-linked extraction, not a substitute for checking active code and the current physical robot state.
