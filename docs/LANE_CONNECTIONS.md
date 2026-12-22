# Semantic lane targets and directional signals

Roads support 1–32 lanes per direction. Lane 1 is leftmost facing travel, with separate numbering for each direction of a two-way road.

## Link lanes semantically

Click the node where a source road ends, open **Lane exits**, then **Edit lane connections on map**. The editor opens in the sidebar so the map remains visible and clickable.

1. Select the incoming road and click a **lane number**. Lane 1 is leftmost facing travel. Only this source lane is highlighted in gold; only its outgoing connections are drawn.
2. Click outgoing lanes directly on the map to toggle them. Hover previews the target and identifies its entry node, direction and lane number. Teal ribbons and arrows show the chosen exits from the gold source lane.
3. Alternatively, choose an outgoing road (`N entry -> N end`) and toggle its numbered lane buttons. You can choose lanes on several roads without typing node IDs or number lists.
4. Click **Apply lane exits** to commit and reset traffic. Apply or **Discard changes** before changing the incoming lane. **Done** returns to map tools; Escape closes the editor and discards unfinished changes.

Expand **Movement priorities (optional)** to set priority for each chosen target lane; **1 is highest**. Choosing a different source lane replaces the preview, keeping other lanes' connections out of view.

Targets need not share a junction, radius, node connection or nearby position with the source. A semantic link allows the native free-space controller to drive from the source lane's end to the chosen directed target lane's entry, then continue along that lane toward the trip destination. Multiple target roads at the same entry node can be selected independently. A two-way road's reverse direction is a separate directed choice.

Existing nodes, roads and lane numbers must exist. Permission does not make walls passable or a physically impossible turn feasible. Birth searches the permitted lane graph, selects only reachable trip destinations and validates its free crossings before insertion. An invalid or physically impossible explicit destination inserts no vehicle. SUMO uses the same semantic connectivity with native transfers between SUMO lane segments; it does not require a SUMO connector across every free-space gap.

Manual lane-exit connections are optional. Starting a run with missing assignments shows a warning listing the node, road, direction and lane. Traffic continues using available inferred routes; some destinations may be unreachable. The warning is repeated for each new run, including recording and evaluation. The Native headless runner warns for batch episodes; interactive RESET responses include `connection_warnings`. A declared trip destination can terminate without a continuing exit. An explicitly empty target list still closes that lane's onward movements. Invalid lane references remain errors.

## Identify nodes

Node IDs appear in dark, bordered **N-number badges**, with white text at a fixed display size and a leader to the actual marker. They are drawn after signals and vehicles. Badges near signal hosts are displaced away from arrows, and badge placement avoids other node badges. The lane editor identifies roads with these same node numbers and their travel direction. Click the actual node marker to open its settings.

## Directional signals

**Place signal node on road** inserts a station on its longitudinal guide. In its **Signals** tab, choose the OUT approach, select **Timers on this approach** (1–3), and click **Apply road timers**. The maximum is the number of lanes. Lane 1 is leftmost facing travel. With two timers, choose the last lane of timer 1; with three, choose the last lanes of timers 1 and 2. The remaining lanes use the final timer. Every group is consecutive and non-empty, and together they cover the entire approach.

Each timer creates a separate light covering its lane group. They run simultaneously, with independent green, yellow, red and offset settings in **Traffic lights**. For seven lanes, boundaries 2 and 5 produce groups 1–2, 3–5 and 6–7. Applying again replaces this approach's previous stop lines, keeps the retained timers' settings in order, and pauses traffic. New timers initially copy the first timer's durations and offset. Use **Edit timings and detectors** to select and configure each light. Existing linked junction groups can still synchronize selected timers when desired.

Select the node's light before **Draw allowed exit**; its permission line remains linked to that particular light and never acts as a trip destination. Save the network or PNG with its `.signals` companion to retain the timer count, lane ranges and timings. Reapply road timers after changing lane counts or widths.

To coordinate lane timers across roads, open **Linked light groups**, choose the same **Linked junction**, and click **Add group** for each extra group you need (up to 64). The membership table lists every light and its lane range; assign lights that should turn green together to the same group. Set **Green for every group**, **Yellow for every group**, and **Tr: all-red between groups**, then **Apply fixed-time rotation**. These fixed durations apply to every assigned physical light at that junction.

Groups rotate in number order: one group green, that group's yellow, every group red for the full **Tr**, then the next group green. Empty groups consume no time. Red durations are calculated and independent offsets are ignored during shared rotation, so they cannot create overlapping greens or shorten clearance. **Individual group timing** and **Apply individual group times** allow different group durations with the same rotation rule. Independent red/offset values are preserved for when the shared cycle is disabled. Existing group assignments survive **Link connected lights**; assignments and timings are saved in `.signals`. Earlier builds support only groups 1 and 2.

The **INCOMING** arrow sits upstream of the stop line and points with traffic entering the signal's node. On a one-way road, one timer can span all lanes; on a two-way road, the stop line spans only the carriageway entering that node. Outgoing lanes remain outside its span. Road-bound lights derive their direction from the chosen incoming approach; select the other incoming road to control the opposite approach. Manually drawn lights retain **Reverse controlled direction**. Timing and detector controls remain in the Traffic lights workspace.

Signal nodes near a free-junction boundary do not extend physical lane ribbons into the free area. Road-bound lights refit when the network resets or their saved signals are loaded. Older anchored lights refit when their road can be identified unambiguously. Timings, light identities, lane ranges and linked group assignments are preserved. Reapply road timers after changing lane counts.

## Priorities and defaults

Overlapping semantic paths participate in Native movement priority even when they originate in different junction groups. Smaller priority numbers take precedence; nonconflicting movements continue. A red-held approach does not reserve precedence over free traffic. **Native simulation -> Junction priority -> Swap priority after a long yield** is off by default. When enabled, it temporarily promotes the oldest eligible vehicle yielding inside the free area after the typed timeout, while immediately obstructing vehicles may clear first. Physical collision checks remain active.

Optional sublane filtering, smooth mixed traffic, RTS refresh, signal spreading, tug assistance, turn negotiation, fleet recovery, vehicle deletion, reservation escape and selected-route visualization default to off. Predictive routing, collision-safe following, ordinary lane changing, signals and automatic spawning remain active.

## Files and checks

Networks save as **.nodes version 11**, or **version 12** when **Remove all arriving vehicles** is enabled on a destination node; signals save as **.signals version 7**. Older network and signal files still load. Old connections preserve their old target direction, lane numbers and priority; opening the editor displays their corresponding entry-node addresses, and applying stores explicit target-road identities. Old files retain their existing routing; missing manual assignments now produce a warning. Earlier application builds cannot read the new file versions.

In a node's **General** tab, **Remove all arriving vehicles** makes it a Native
destination that ends every incoming trip. It needs no manual onward lane exits,
even if onward roads or exit assignments remain in the design. A standalone
removal destination inside an open junction receives automatic incoming links.
Other junctions can also run without manual lane-exit assignments, with a warning. Turning removal
off restores ordinary destination behavior; clearing **Trip destination** also
clears removal. Vehicles spawned at the node can still depart. Completed arrivals
retain their stopped-time statistics and count as destination completions.

The seven-lane example remains available under File -> Examples. Its existing rules are preserved on import.

See [semantic-routing validation](lane-routing-validation/SEMANTIC_REVIEW.md) for test coverage and logs.
