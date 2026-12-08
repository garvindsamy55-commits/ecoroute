/**
 * EcoRoute: 3D Warehouse Simulation
 * Module: navigation_graph.js
 * Purpose: Graph definition, Dijkstra, A*, and Energy-Aware A* pathfinding.
 */

class NavigationGraph {
    constructor() {
        this.nodes = new Map(); // id -> { id, x, z, label, type }
        this.edges = new Map(); // id -> [ { to, distance, energy, turns, isBlocked } ]
        this.obstacles = new Set(); // set of blocked node ids or edge keys
        this.weights = {
            alpha: 1.0,  // Distance weight
            beta: 2.5,   // Turn penalty weight
            gamma: 1.5,  // Acceleration/deceleration transition weight
            delta: 0.8   // Congestion/clearance penalty weight
        };

        this.initWarehouseGraph();
    }

    addNode(id, x, z, label = "", type = "aisle") {
        this.nodes.set(id, { id, x, z, label: label || id, type });
        if (!this.edges.has(id)) {
            this.edges.set(id, []);
        }
    }

    addEdge(fromId, toId, bidirectional = true) {
        const fromNode = this.nodes.get(fromId);
        const toNode = this.nodes.get(toId);
        if (!fromNode || !toNode) return;

        const dx = toNode.x - fromNode.x;
        const dz = toNode.z - fromNode.z;
        const distance = Math.hypot(dx, dz);

        // Add edge
        const edgeListFrom = this.edges.get(fromId);
        if (!edgeListFrom.some(e => e.to === toId)) {
            edgeListFrom.push({ to: toId, distance, isBlocked: false });
        }

        if (bidirectional) {
            const edgeListTo = this.edges.get(toId);
            if (!edgeListTo.some(e => e.to === fromId)) {
                edgeListTo.push({ to: fromId, distance, isBlocked: false });
            }
        }
    }

    initWarehouseGraph() {
        // Warehouse coordinate space:
        // X: -26 to +26 (width 52m)
        // Z: -18 to +18 (length 36m)
        //
        // 6 Rack Rows parallel along Z axis at X = -15, -9, -3, +3, +9, +15
        // Aisles are between and around racks:
        // Aisle X coordinates: -21 (West main), -12, -6, 0 (Center broadway), +6, +12, +21 (East main)
        // Cross-Aisle Z coordinates: -15 (North cross), -5 (North-mid), +5 (South-mid), +15 (South cross)

        const aisleX = [-21, -12, -6, 0, 6, 12, 21];
        const crossZ = [-15, -5, 5, 15];

        // 1. Create Grid Intersection Nodes
        for (let i = 0; i < aisleX.length; i++) {
            for (let j = 0; j < crossZ.length; j++) {
                const id = `INT_${i}_${j}`;
                this.addNode(id, aisleX[i], crossZ[j], `Way ${i}-${j}`, "intersection");
            }
        }

        // Connect intersections horizontally (along cross aisles)
        for (let j = 0; j < crossZ.length; j++) {
            for (let i = 0; i < aisleX.length - 1; i++) {
                this.addEdge(`INT_${i}_${j}`, `INT_${i+1}_${j}`);
            }
        }

        // Connect intersections vertically (along main aisles)
        for (let i = 0; i < aisleX.length; i++) {
            for (let j = 0; j < crossZ.length - 1; j++) {
                this.addEdge(`INT_${i}_${j}`, `INT_${i}_${j+1}`);
            }
        }

        // 2. Add Special Hubs
        // Charging Station
        this.addNode("CHARGE_BAY", -21, 15, "⚡ Charging Bay", "charging");
        this.addEdge("CHARGE_BAY", "INT_0_3");

        // Staging / Loading Bay
        this.addNode("STAGING_BAY", -21, -15, "📦 Staging & Inbound", "staging");
        this.addEdge("STAGING_BAY", "INT_0_0");

        // Outbound Shipping Bay
        this.addNode("SHIPPING_BAY", 21, 15, "🚚 Outbound Shipping", "shipping");
        this.addEdge("SHIPPING_BAY", "INT_6_3");

        // 3. Add Rack Storage Nodes (Pick & Drop locations)
        // 6 Rack Rows: Rack A (-15), Rack B (-9), Rack C (-3), Rack D (+3), Rack E (+9), Rack F (+15)
        const rackConfigs = [
            { name: "Rack A", x: -15, accessAisleIdx: 1 }, // access from X = -12
            { name: "Rack B", x: -9,  accessAisleIdx: 2 }, // access from X = -6
            { name: "Rack C", x: -3,  accessAisleIdx: 3 }, // access from X = 0
            { name: "Rack D", x: 3,   accessAisleIdx: 4 }, // access from X = +6
            { name: "Rack E", x: 9,   accessAisleIdx: 5 }, // access from X = +12
            { name: "Rack F", x: 15,  accessAisleIdx: 6 }  // access from X = +21
        ];

        // Rack bins along Z
        const rackZ = [-12, -8, -2, 2, 8, 12];
        const rackLabels = ["02", "04", "06", "08", "10", "12"];

        rackConfigs.forEach((rack) => {
            rackZ.forEach((zVal, idx) => {
                const rackId = `${rack.name.replace(" ", "_")}-${rackLabels[idx]}`;
                const aisleNodeId = `AISLE_${rack.accessAisleIdx}_${idx}`;
                
                // Add access waypoint in the aisle
                this.addNode(aisleNodeId, aisleX[rack.accessAisleIdx], zVal, `${rack.name} Aisle ${rackLabels[idx]}`, "rack_access");
                
                // Connect aisle waypoint to nearest cross intersections
                // Determine which cross aisles are above and below
                if (zVal < -5) {
                    this.addEdge(`INT_${rack.accessAisleIdx}_0`, aisleNodeId);
                    this.addEdge(aisleNodeId, `INT_${rack.accessAisleIdx}_1`);
                } else if (zVal < 5) {
                    this.addEdge(`INT_${rack.accessAisleIdx}_1`, aisleNodeId);
                    this.addEdge(aisleNodeId, `INT_${rack.accessAisleIdx}_2`);
                } else {
                    this.addEdge(`INT_${rack.accessAisleIdx}_2`, aisleNodeId);
                    this.addEdge(aisleNodeId, `INT_${rack.accessAisleIdx}_3`);
                }

                // Add the actual rack node
                this.addNode(rackId, rack.x, zVal, `${rack.name}-${rackLabels[idx]}`, "rack_station");
                this.addEdge(aisleNodeId, rackId);
            });
        });
    }

    setObstacle(nodeId, isBlocked = true) {
        if (isBlocked) {
            this.obstacles.add(nodeId);
        } else {
            this.obstacles.delete(nodeId);
        }
    }

    clearObstacles() {
        this.obstacles.clear();
    }

    isBlocked(nodeId) {
        return this.obstacles.has(nodeId);
    }

    // Heuristic: Euclidean distance
    heuristic(fromId, toId) {
        const a = this.nodes.get(fromId);
        const b = this.nodes.get(toId);
        if (!a || !b) return 0;
        return Math.hypot(a.x - b.x, a.z - b.z);
    }

    // Compute heading in degrees from node a to node b
    computeHeading(fromId, toId) {
        const a = this.nodes.get(fromId);
        const b = this.nodes.get(toId);
        if (!a || !b) return 0;
        const dx = b.x - a.x;
        const dz = b.z - a.z;
        return Math.atan2(dx, dz) * (180 / Math.PI);
    }

    /**
     * Compute path using specified algorithm:
     * - 'ecoroute': Energy-Aware A* (minimizes distance + turns + accel + proximity)
     * - 'astar': Conventional Shortest-Path A* (minimizes pure geometric distance)
     * - 'dijkstra': Uniform Cost Search
     */
    findPath(startId, goalId, algorithm = "ecoroute", currentHeading = 0) {
        if (!this.nodes.has(startId) || !this.nodes.has(goalId)) {
            return { success: false, path: [], distance: 0, energy: 0, turns: 0, timeSeconds: 0 };
        }

        // Min-heap priority queue
        const openSet = [];
        const pushOpen = (item) => {
            openSet.push(item);
            openSet.sort((a, b) => a.f - b.f);
        };
        const popOpen = () => openSet.shift();

        // gScore maps stateKey -> accumulated cost
        // StateKey: for EcoRoute we use `nodeId_headingBucket` to track orientation state
        const gScore = new Map();
        const cameFrom = new Map();
        const closedSet = new Set();

        const initialHeadingBucket = Math.round(currentHeading / 90) * 90;
        const startStateKey = algorithm === "ecoroute" ? `${startId}_${initialHeadingBucket}` : startId;

        gScore.set(startStateKey, 0);

        const hStart = (algorithm === "dijkstra") ? 0 : this.heuristic(startId, goalId);
        pushOpen({
            nodeId: startId,
            heading: currentHeading,
            stateKey: startStateKey,
            f: hStart,
            g: 0
        });

        let targetReachedState = null;

        while (openSet.length > 0) {
            const current = popOpen();

            if (closedSet.has(current.stateKey)) continue;
            closedSet.add(current.stateKey);

            if (current.nodeId === goalId) {
                targetReachedState = current;
                break;
            }

            const neighbors = this.edges.get(current.nodeId) || [];
            for (const edge of neighbors) {
                const neighborId = edge.to;

                // Skip blocked nodes
                if (this.isBlocked(neighborId)) continue;

                // Edge traversal distance
                const segDist = edge.distance;
                const newHeading = this.computeHeading(current.nodeId, neighborId);

                let stepCost = segDist;
                let stepEnergy = segDist * this.weights.alpha;

                // Evaluate turning angle
                let angleDiff = Math.abs(newHeading - current.heading);
                if (angleDiff > 180) angleDiff = 360 - angleDiff;
                const turnUnits = angleDiff / 90.0;

                if (algorithm === "ecoroute") {
                    // Multi-factor Energy Calculation
                    const turnEnergy = this.weights.beta * turnUnits;
                    const accelCount = turnUnits > 0.1 ? 2 : 0;
                    const accelEnergy = this.weights.gamma * accelCount;

                    // Obstacle proximity penalty: if neighbor is near a blocked node
                    let proximityPenalty = 0;
                    for (const obs of this.obstacles) {
                        const obsNode = this.nodes.get(obs);
                        const nNode = this.nodes.get(neighborId);
                        if (obsNode && nNode) {
                            const d = Math.hypot(nNode.x - obsNode.x, nNode.z - obsNode.z);
                            if (d < 6.0) {
                                proximityPenalty += Math.max(0, 6.0 - d) * this.weights.delta;
                            }
                        }
                    }

                    stepEnergy += turnEnergy + accelEnergy + proximityPenalty;
                    stepCost = stepEnergy;
                } else if (algorithm === "astar") {
                    // Conventional A*: strictly distance
                    stepCost = segDist;
                } else if (algorithm === "dijkstra") {
                    // Dijkstra: distance
                    stepCost = segDist;
                }

                const tentativeG = current.g + stepCost;
                const headingBucket = Math.round(newHeading / 90) * 90;
                const neighborStateKey = algorithm === "ecoroute" ? `${neighborId}_${headingBucket}` : neighborId;

                if (!gScore.has(neighborStateKey) || tentativeG < gScore.get(neighborStateKey)) {
                    gScore.set(neighborStateKey, tentativeG);
                    cameFrom.set(neighborStateKey, current);

                    let h = 0;
                    if (algorithm === "ecoroute") {
                        h = this.heuristic(neighborId, goalId) * this.weights.alpha;
                    } else if (algorithm === "astar") {
                        h = this.heuristic(neighborId, goalId);
                    }

                    pushOpen({
                        nodeId: neighborId,
                        heading: newHeading,
                        stateKey: neighborStateKey,
                        f: tentativeG + h,
                        g: tentativeG
                    });
                }
            }
        }

        if (!targetReachedState) {
            return { success: false, path: [], distance: 0, energy: 0, turns: 0, timeSeconds: 0 };
        }

        // Reconstruct path
        const pathNodes = [];
        let curr = targetReachedState;
        while (curr) {
            pathNodes.push(curr.nodeId);
            curr = cameFrom.get(curr.stateKey);
        }
        pathNodes.reverse();

        // Calculate detailed metrics for the final path
        return this.evaluatePathMetrics(pathNodes, currentHeading);
    }

    evaluatePathMetrics(nodeIds, startHeading = 0) {
        if (!nodeIds || nodeIds.length < 2) {
            return {
                success: true,
                path: nodeIds,
                coordinates: nodeIds.map(id => this.nodes.get(id)),
                distance: 0,
                energy: 0,
                turns: 0,
                timeSeconds: 0,
                breakdown: { distance: 0, turning: 0, acceleration: 0, proximity: 0 }
            };
        }

        let totalDist = 0;
        let totalTurns = 0;
        let totalAccel = 1; // start from rest
        let currentHeading = startHeading;
        const coords = [];

        for (let i = 0; i < nodeIds.length; i++) {
            coords.push(this.nodes.get(nodeIds[i]));
        }

        for (let i = 0; i < nodeIds.length - 1; i++) {
            const a = coords[i];
            const b = coords[i + 1];
            const segDist = Math.hypot(b.x - a.x, b.z - a.z);
            totalDist += segDist;

            const segHeading = Math.atan2(b.x - a.x, b.z - a.z) * (180 / Math.PI);
            let angleDiff = Math.abs(segHeading - currentHeading);
            if (angleDiff > 180) angleDiff = 360 - angleDiff;

            if (angleDiff > 15) {
                totalTurns += 1;
                totalAccel += 2; // decel + re-accel
            }
            currentHeading = segHeading;
        }

        totalAccel += 1; // final stop

        // Obstacle proximity
        let proxPenalty = 0;
        for (const pt of coords) {
            for (const obs of this.obstacles) {
                const obsNode = this.nodes.get(obs);
                if (obsNode) {
                    const d = Math.hypot(pt.x - obsNode.x, pt.z - obsNode.z);
                    if (d < 5.0) {
                        proxPenalty += Math.max(0, 5.0 - d);
                    }
                }
            }
        }

        const eDist = totalDist * this.weights.alpha;
        const eTurn = totalTurns * this.weights.beta;
        const eAccel = totalAccel * this.weights.gamma;
        const eProx = proxPenalty * this.weights.delta;
        const totalEnergy = eDist + eTurn + eAccel + eProx;

        // Estimated travel time (average cruising speed 1.5 m/s + 2.0s per turn)
        const travelTime = (totalDist / 1.5) + (totalTurns * 2.2);

        return {
            success: true,
            path: nodeIds,
            coordinates: coords,
            distance: Number(totalDist.toFixed(1)),
            energy: Number(totalEnergy.toFixed(1)),
            turns: totalTurns,
            timeSeconds: Number(travelTime.toFixed(1)),
            breakdown: {
                distance: Number(eDist.toFixed(1)),
                turning: Number(eTurn.toFixed(1)),
                acceleration: Number(eAccel.toFixed(1)),
                proximity: Number(eProx.toFixed(1))
            }
        };
    }
}

// Export for browser
if (typeof window !== "undefined") {
    window.NavigationGraph = NavigationGraph;
}
