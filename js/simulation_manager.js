/**
 * EcoRoute: 3D Warehouse Simulation
 * Module: simulation_manager.js  (v2 – fixed robot movement)
 * Purpose: Three.js runtime orchestration, path rendering, kinematics, obstacle handling, camera controls.
 */

class SimulationManager {
    constructor(canvasContainer) {
        this.container = canvasContainer;
        this.scene = null;
        this.camera = null;
        this.renderer = null;
        this.controls = null;

        // Subsystems
        this.warehouse = null;
        this.robot = null;
        this.navGraph = null;

        // Path visualizers
        this.routeMeshes = {
            eco: null,
            shortest: null,
            detour: null,
            traveled: null,
            targetBeacon: null
        };

        // Traveled path points
        this.traveledPoints = [];

        // ─── Navigation State ──────────────────────────────────────────────────
        // activePath = array of { id, x, z } node objects (guaranteed non-null)
        this.activePath = [];
        this.currentWaypointIndex = 0;
        this.activeAlgorithm = "ecoroute";
        this.startNodeId = "CHARGE_BAY";
        this.goalNodeId  = "Rack_D-08";

        // ─── Simulation Parameters ─────────────────────────────────────────────
        this.isRunning  = false;
        this.isPaused   = false;
        this.simSpeed   = 1.0;
        this.robotCruisingSpeed = 4.0;   // world-units per second (scaled to warehouse)
        this.robotTurnSpeed     = 200.0; // degrees per second

        // Real-time clock for accurate deltaTime
        this._lastTimestamp = null;

        // ─── Telemetry ─────────────────────────────────────────────────────────
        this.telemetry = {
            distanceTraveled: 0,
            distanceRemaining: 0,
            energyConsumed: 0,
            currentSpeed: 0,
            battery: 100.0,
            status: "IDLE",
            turnsExecuted: 0
        };

        // ─── Camera ────────────────────────────────────────────────────────────
        this.cameraMode       = "isometric";
        this.isFollowingRobot = false;

        // ─── Obstacle Tracking ─────────────────────────────────────────────────
        this.activeObstacleNode    = null;
        this.obstacleSimTriggered  = false;
        this.obstacleHandling      = false; // guard against repeated re-route

        // ─── UI Callbacks ──────────────────────────────────────────────────────
        this.onTelemetryUpdate  = null;
        this.onComparisonUpdate = null;
        this.onStatusChange     = null;

        this.initThree();
        this.initSceneObjects();
        this.setupEventListeners();
        this.animate = this.animate.bind(this);
        requestAnimationFrame(this.animate);
    }

    // ══════════════════════════════════════════════════════════════════════════
    //  THREE.JS SETUP
    // ══════════════════════════════════════════════════════════════════════════
    initThree() {
        const width  = this.container.clientWidth  || 800;
        const height = this.container.clientHeight || 600;

        this.scene = new THREE.Scene();
        this.scene.background = new THREE.Color(0x0A0F1D);
        this.scene.fog = new THREE.FogExp2(0x0A0F1D, 0.010);

        this.camera = new THREE.PerspectiveCamera(40, width / height, 0.5, 300);
        this.setCameraIsometric();

        this.renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: "high-performance" });
        this.renderer.setSize(width, height);
        this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
        this.renderer.shadowMap.enabled = true;
        this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
        this.container.appendChild(this.renderer.domElement);

        this.controls = new THREE.OrbitControls(this.camera, this.renderer.domElement);
        this.controls.enableDamping  = true;
        this.controls.dampingFactor  = 0.08;
        this.controls.maxPolarAngle  = Math.PI / 2.05;
        this.controls.minDistance    = 8;
        this.controls.maxDistance    = 120;
        this.controls.target.set(0, 1, 0);

        // Lighting
        const ambient = new THREE.AmbientLight(0xE0F2FE, 0.7);
        this.scene.add(ambient);

        const hemi = new THREE.HemisphereLight(0x38BDF8, 0x1E293B, 0.6);
        hemi.position.set(0, 30, 0);
        this.scene.add(hemi);

        const sun = new THREE.DirectionalLight(0xFFFFFF, 1.1);
        sun.position.set(35, 45, 25);
        sun.castShadow = true;
        sun.shadow.mapSize.width  = 2048;
        sun.shadow.mapSize.height = 2048;
        sun.shadow.camera.near = 10;
        sun.shadow.camera.far  = 120;
        const d = 35;
        sun.shadow.camera.left   = -d;
        sun.shadow.camera.right  =  d;
        sun.shadow.camera.top    =  d;
        sun.shadow.camera.bottom = -d;
        sun.shadow.bias = -0.0005;
        this.scene.add(sun);
    }

    setCameraIsometric() {
        this.isFollowingRobot = false;
        this.cameraMode = "isometric";
        this.tweenCamera(new THREE.Vector3(34, 38, 34), new THREE.Vector3(0, 1, 0));
    }

    setCameraTopView() {
        this.isFollowingRobot = false;
        this.cameraMode = "top";
        this.tweenCamera(new THREE.Vector3(0, 68, 0.1), new THREE.Vector3(0, 0, 0));
    }

    toggleFollowRobot() {
        this.isFollowingRobot = !this.isFollowingRobot;
        this.cameraMode = this.isFollowingRobot ? "follow" : "isometric";
        return this.isFollowingRobot;
    }

    resetCamera() { this.setCameraIsometric(); }

    tweenCamera(targetPos, lookAt) {
        if (!this.controls) return;
        const startPos  = this.camera.position.clone();
        const startLook = this.controls.target.clone();
        let t = 0;
        const id = setInterval(() => {
            t += 0.06;
            if (t >= 1.0) {
                this.camera.position.copy(targetPos);
                this.controls.target.copy(lookAt);
                clearInterval(id);
            } else {
                this.camera.position.lerpVectors(startPos, targetPos, t);
                this.controls.target.lerpVectors(startLook, lookAt, t);
            }
        }, 16);
    }

    // ══════════════════════════════════════════════════════════════════════════
    //  SCENE OBJECTS
    // ══════════════════════════════════════════════════════════════════════════
    initSceneObjects() {
        this.navGraph = new NavigationGraph();
        this.warehouse = new WarehouseBuilder(this.scene);
        this.warehouse.buildWarehouse();

        this.robot = new RobotModel(this.scene);

        // Place robot at start node
        const startNode = this.navGraph.nodes.get(this.startNodeId);
        if (startNode) {
            this.robot.setPosition(startNode.x, startNode.z);
        } else {
            this.robot.setPosition(-21, 15);
        }

        this.createTargetBeacon();
        this.calculateAndDisplayRoutes();
    }

    setupEventListeners() {
        window.addEventListener("resize", () => {
            if (!this.container) return;
            const w = this.container.clientWidth;
            const h = this.container.clientHeight;
            this.camera.aspect = w / h;
            this.camera.updateProjectionMatrix();
            this.renderer.setSize(w, h);
        });
    }

    // ══════════════════════════════════════════════════════════════════════════
    //  TARGET BEACON
    // ══════════════════════════════════════════════════════════════════════════
    createTargetBeacon() {
        const group = new THREE.Group();

        const beamGeo = new THREE.CylinderGeometry(0.08, 0.08, 6.0, 16);
        const beamMat = new THREE.MeshBasicMaterial({ color: 0x10B981, transparent: true, opacity: 0.6 });
        const beam = new THREE.Mesh(beamGeo, beamMat);
        beam.position.y = 3.0;
        group.add(beam);

        const ringGeo = new THREE.RingGeometry(0.8, 1.2, 32);
        const ringMat = new THREE.MeshBasicMaterial({ color: 0x10B981, transparent: true, opacity: 0.85, side: THREE.DoubleSide });
        const ring = new THREE.Mesh(ringGeo, ringMat);
        ring.rotation.x = -Math.PI / 2;
        ring.position.y = 0.05;
        group.add(ring);

        group.ring = ring;
        group.position.set(3, 0, 2);

        this.scene.add(group);
        this.routeMeshes.targetBeacon = group;
    }

    updateTargetBeaconPosition(x, z) {
        if (this.routeMeshes.targetBeacon) {
            this.routeMeshes.targetBeacon.position.set(x, 0, z);
        }
    }

    // ══════════════════════════════════════════════════════════════════════════
    //  PATH CALCULATION
    // ══════════════════════════════════════════════════════════════════════════

    /**
     * Build coordinate array from path result, filtering out null nodes.
     * Each element guaranteed to have { id, x, z }.
     */
    _buildCoordArray(result) {
        if (!result.success || !result.path || result.path.length === 0) return [];
        const coords = [];
        for (const nodeId of result.path) {
            const node = this.navGraph.nodes.get(nodeId);
            if (node) coords.push({ id: nodeId, x: node.x, z: node.z });
        }
        return coords;
    }

    calculateAndDisplayRoutes() {
        const currentHeading = this.robot ? this.robot.heading : 0;

        const ecoResult      = this.navGraph.findPath(this.startNodeId, this.goalNodeId, "ecoroute", currentHeading);
        const shortestResult = this.navGraph.findPath(this.startNodeId, this.goalNodeId, "astar",    currentHeading);

        const ecoCoords      = this._buildCoordArray(ecoResult);
        const shortestCoords = this._buildCoordArray(shortestResult);

        this.renderRouteLine("eco",      ecoCoords,      0x10B981, 0.16, 0.28);
        this.renderRouteLine("shortest", shortestCoords, 0xEF4444, 0.12, 0.25, true);

        // Beacon at goal
        const goalNode = this.navGraph.nodes.get(this.goalNodeId);
        if (goalNode) this.updateTargetBeaconPosition(goalNode.x, goalNode.z);

        // Set active path
        this.activePath = (this.activeAlgorithm === "ecoroute") ? ecoCoords : shortestCoords;
        this.currentWaypointIndex = 0;

        // Snap robot to first waypoint of path (= start node)
        if (this.activePath.length > 0 && !this.isRunning) {
            const first = this.activePath[0];
            this.robot.setPosition(first.x, first.z);
        }

        // Comparison panel
        if (this.onComparisonUpdate) {
            const savings = (shortestResult.energy > 0)
                ? (((shortestResult.energy - ecoResult.energy) / shortestResult.energy) * 100).toFixed(1)
                : "0.0";
            this.onComparisonUpdate({ eco: ecoResult, shortest: shortestResult, savings });
        }

        this.telemetry.distanceRemaining = (this.activeAlgorithm === "ecoroute")
            ? ecoResult.distance
            : shortestResult.distance;
        this.updateTelemetryHUD();
    }

    // ══════════════════════════════════════════════════════════════════════════
    //  ROUTE LINE RENDERING
    // ══════════════════════════════════════════════════════════════════════════
    renderRouteLine(key, coordArray, colorHex, radius, elevY, dashed = false) {
        if (this.routeMeshes[key]) {
            this.scene.remove(this.routeMeshes[key]);
            this.routeMeshes[key] = null;
        }
        if (!coordArray || coordArray.length < 2) return;

        const pts   = coordArray.map(c => new THREE.Vector3(c.x, elevY, c.z));
        const curve = new THREE.CatmullRomCurve3(pts, false, "chordal", 0.1);
        const geo   = new THREE.TubeGeometry(curve, pts.length * 12, radius, 8, false);
        const mat   = new THREE.MeshStandardMaterial({
            color: colorHex,
            emissive: colorHex,
            emissiveIntensity: 0.7,
            roughness: 0.2,
            metalness: 0.5,
            transparent: dashed,
            opacity: dashed ? 0.65 : 0.95
        });
        const mesh = new THREE.Mesh(geo, mat);
        this.scene.add(mesh);
        this.routeMeshes[key] = mesh;
    }

    renderTraveledPath() {
        if (this.routeMeshes.traveled) this.scene.remove(this.routeMeshes.traveled);
        if (this.traveledPoints.length < 2) return;
        const curve = new THREE.CatmullRomCurve3(this.traveledPoints, false, "chordal", 0.05);
        const geo   = new THREE.TubeGeometry(curve, this.traveledPoints.length * 4, 0.09, 6, false);
        const mat   = new THREE.MeshBasicMaterial({ color: 0x38BDF8, transparent: true, opacity: 0.75 });
        const mesh  = new THREE.Mesh(geo, mat);
        this.scene.add(mesh);
        this.routeMeshes.traveled = mesh;
    }

    // ══════════════════════════════════════════════════════════════════════════
    //  SIMULATION CONTROLS
    // ══════════════════════════════════════════════════════════════════════════
    startSimulation() {
        if (!this.isRunning) {
            // Fresh start: snap robot to first waypoint, reset telemetry counters
            if (this.activePath.length > 0) {
                const first = this.activePath[0];
                this.robot.setPosition(first.x, first.z);
            }
            this.currentWaypointIndex = 0;
            this.traveledPoints = [];
            this.telemetry.distanceTraveled = 0;
            this.telemetry.energyConsumed   = 0;
            this.telemetry.turnsExecuted    = 0;
            this.telemetry.battery          = 100.0;
            this.robot.updateBattery(100.0);
            this._lastTimestamp = null;

            this.isRunning = true;
            this.isPaused  = false;
            this.robot.status        = "NAVIGATING";
            this.telemetry.status    = "NAVIGATING";
            this.obstacleHandling    = false;
            if (this.onStatusChange) this.onStatusChange("NAVIGATING");

        } else if (this.isPaused) {
            this.isPaused = false;
            this._lastTimestamp = null;
            this.robot.status     = "NAVIGATING";
            this.telemetry.status = "NAVIGATING";
            if (this.onStatusChange) this.onStatusChange("NAVIGATING");
        }
    }

    pauseSimulation() {
        if (this.isRunning && !this.isPaused) {
            this.isPaused = true;
            this.telemetry.status = "PAUSED";
            this.robot.status = "IDLE";
            if (this.onStatusChange) this.onStatusChange("PAUSED");
        }
    }

    resumeSimulation() { this.startSimulation(); }

    resetSimulation() {
        this.isRunning  = false;
        this.isPaused   = false;
        this.obstacleSimTriggered = false;
        this.obstacleHandling     = false;
        this._lastTimestamp       = null;

        // Reset robot to start
        const startNode = this.navGraph.nodes.get(this.startNodeId);
        if (startNode) {
            this.robot.setPosition(startNode.x, startNode.z);
            this.robot.setHeading(0);
        }
        this.robot.updateBattery(100.0);
        this.robot.setWarningState(false);
        this.robot.status = "IDLE";

        this.telemetry = {
            distanceTraveled: 0,
            distanceRemaining: 0,
            energyConsumed: 0,
            currentSpeed: 0,
            battery: 100.0,
            status: "IDLE",
            turnsExecuted: 0
        };

        this.traveledPoints = [];
        ["traveled", "detour"].forEach(k => {
            if (this.routeMeshes[k]) {
                this.scene.remove(this.routeMeshes[k]);
                this.routeMeshes[k] = null;
            }
        });

        this.warehouse.clearAllObstacles();
        this.navGraph.clearObstacles();
        this.calculateAndDisplayRoutes();
        if (this.onStatusChange) this.onStatusChange("IDLE");
    }

    setSpeed(v)    { this.simSpeed = v; }
    setAlgorithm(a) {
        this.activeAlgorithm = a;
        if (!this.isRunning) this.calculateAndDisplayRoutes();
    }

    setStartNode(nodeId) {
        this.startNodeId = nodeId;
        if (!this.isRunning) {
            const node = this.navGraph.nodes.get(nodeId);
            if (node) this.robot.setPosition(node.x, node.z);
            this.calculateAndDisplayRoutes();
        }
    }

    setGoalNode(nodeId) {
        this.goalNodeId = nodeId;
        if (!this.isRunning) this.calculateAndDisplayRoutes();
    }

    // ══════════════════════════════════════════════════════════════════════════
    //  OBSTACLE HANDLING
    // ══════════════════════════════════════════════════════════════════════════
    addObstacleAtActiveRoute() {
        if (!this.activePath || this.activePath.length < 2) {
            this.dropObstacleById("INT_3_2");
            return;
        }
        const ahead = Math.min(this.currentWaypointIndex + 3, this.activePath.length - 1);
        const node  = this.activePath[ahead];
        if (node && node.id) this.dropObstacleById(node.id);
    }

    dropObstacleById(nodeId) {
        const node = this.navGraph.nodes.get(nodeId);
        if (!node) return;
        this.navGraph.setObstacle(nodeId, true);
        this.warehouse.addObstacleMesh(nodeId, node.x, node.z);
        this.activeObstacleNode = nodeId;
        if (!this.isRunning) this.calculateAndDisplayRoutes();
    }

    handleObstacleDetection(blockedNodeId) {
        if (this.obstacleHandling) return;
        this.obstacleHandling = true;

        this.robot.setWarningState(true);
        this.telemetry.status = "OBSTACLE DETECTED";
        if (this.onStatusChange) this.onStatusChange("OBSTACLE DETECTED");

        // Brief pause before rerouting
        setTimeout(() => this.recalculateRouteAroundObstacle(), Math.round(1200 / this.simSpeed));
    }

    recalculateRouteAroundObstacle() {
        this.telemetry.status = "RE-ROUTING (ENERGY AWARE)";
        if (this.onStatusChange) this.onStatusChange("RE-ROUTING");

        // Find closest unblocked graph node to current robot position
        let closestId   = null;
        let minDist     = Infinity;
        for (const [id, node] of this.navGraph.nodes) {
            if (this.navGraph.isBlocked(id)) continue;
            const d = Math.hypot(node.x - this.robot.position.x, node.z - this.robot.position.z);
            if (d < minDist) { minDist = d; closestId = id; }
        }

        const detour = this.navGraph.findPath(closestId, this.goalNodeId, "ecoroute", this.robot.heading);
        const detourCoords = this._buildCoordArray(detour);

        if (detour.success && detourCoords.length > 0) {
            this.activePath = detourCoords;
            this.currentWaypointIndex = 0;
            this.renderRouteLine("detour", detourCoords, 0xF59E0B, 0.18, 0.32);

            setTimeout(() => {
                this.robot.setWarningState(false);
                this.telemetry.status = "NAVIGATING";
                this.obstacleHandling = false;
                if (this.onStatusChange) this.onStatusChange("NAVIGATING");
            }, Math.round(800 / this.simSpeed));
        } else {
            this.telemetry.status = "NO FEASIBLE ROUTE";
            if (this.onStatusChange) this.onStatusChange("NO FEASIBLE ROUTE");
            this.isRunning = false;
        }
    }

    // ══════════════════════════════════════════════════════════════════════════
    //  DEFAULT DEMO
    // ══════════════════════════════════════════════════════════════════════════
    runDefaultDemonstration() {
        this.resetSimulation();
        this.setCameraIsometric();
        this.startNodeId = "CHARGE_BAY";
        this.goalNodeId  = "Rack_D-08";
        this.activeAlgorithm = "ecoroute";
        this.calculateAndDisplayRoutes();

        setTimeout(() => { this.startSimulation(); }, 800);

        setTimeout(() => {
            if (this.isRunning && !this.obstacleSimTriggered) {
                this.obstacleSimTriggered = true;
                this.addObstacleAtActiveRoute();
            }
        }, 5000);
    }

    // ══════════════════════════════════════════════════════════════════════════
    //  TELEMETRY HUD
    // ══════════════════════════════════════════════════════════════════════════
    updateTelemetryHUD() {
        if (!this.onTelemetryUpdate) return;
        this.onTelemetryUpdate({
            distanceTraveled: Number(this.telemetry.distanceTraveled.toFixed(1)),
            distanceRemaining: Number(Math.max(0, this.telemetry.distanceRemaining).toFixed(1)),
            energyConsumed: Number(this.telemetry.energyConsumed.toFixed(1)),
            speed: Number(this.telemetry.currentSpeed.toFixed(2)),
            battery: Number(this.telemetry.battery.toFixed(0)),
            turns: this.telemetry.turnsExecuted,
            status: this.telemetry.status,
            pose: {
                x: Number(this.robot.position.x.toFixed(1)),
                z: Number(this.robot.position.z.toFixed(1)),
                heading: Number(this.robot.heading.toFixed(0))
            }
        });
    }

    // ══════════════════════════════════════════════════════════════════════════
    //  MAIN ANIMATION LOOP  (fixed deltaTime from real clock)
    // ══════════════════════════════════════════════════════════════════════════
    animate(timestamp) {
        requestAnimationFrame(this.animate);

        // ── Real deltaTime (capped at 100 ms to avoid spiral-of-death after tab focus) ──
        if (this._lastTimestamp === null) this._lastTimestamp = timestamp;
        const rawDelta = Math.min((timestamp - this._lastTimestamp) / 1000, 0.1);
        this._lastTimestamp = timestamp;
        const dt = rawDelta * this.simSpeed;

        // ── Beacon pulse ──
        if (this.routeMeshes.targetBeacon && this.routeMeshes.targetBeacon.ring) {
            const s = 1.0 + Math.sin(timestamp * 0.005) * 0.2;
            this.routeMeshes.targetBeacon.ring.scale.set(s, s, 1);
        }

        // ── Camera follow ──
        if (this.isFollowingRobot && this.robot) {
            const t = this.robot.position;
            this.controls.target.lerp(new THREE.Vector3(t.x, 1, t.z), 0.08);
            this.camera.position.set(t.x + 20, 24, t.z + 20);
        }

        // ── Robot navigation ──
        if (this.isRunning && !this.isPaused && !this.obstacleHandling) {
            this._stepRobot(dt);
        } else {
            this.robot.update(dt, 0);
        }

        this.controls.update();
        this.renderer.render(this.scene, this.camera);
    }

    // ══════════════════════════════════════════════════════════════════════════
    //  ROBOT MOVEMENT STEP
    // ══════════════════════════════════════════════════════════════════════════
    _stepRobot(dt) {
        const path = this.activePath;

        // ── Check if entire path has been completed ──
        if (this.currentWaypointIndex >= path.length - 1) {
            // Arrived!
            this.isRunning = false;
            this.telemetry.currentSpeed = 0;
            this.telemetry.status = "DESTINATION REACHED";
            this.robot.status = "IDLE";
            this.robot.update(dt, 0);
            this.updateTelemetryHUD();
            if (this.onStatusChange) this.onStatusChange("DESTINATION REACHED");
            return;
        }

        const nextWp = path[this.currentWaypointIndex + 1];
        if (!nextWp) {
            this.robot.update(dt, 0);
            return;
        }

        // ── Obstacle check: is the next node blocked? ──
        if (nextWp.id && this.navGraph.isBlocked(nextWp.id)) {
            const dist = Math.hypot(nextWp.x - this.robot.position.x, nextWp.z - this.robot.position.z);
            if (dist < 5.0) {
                this.handleObstacleDetection(nextWp.id);
                this.robot.update(dt, 0);
                return;
            }
        }

        // ── Vector to next waypoint ──
        const dx = nextWp.x - this.robot.position.x;
        const dz = nextWp.z - this.robot.position.z;
        const distToWp = Math.hypot(dx, dz);

        // ── Waypoint reached? ──
        if (distToWp < 0.35) {
            this.currentWaypointIndex++;
            this.telemetry.turnsExecuted++;
            this.telemetry.energyConsumed += this.navGraph.weights.beta * 0.5;
            this.robot.update(dt, this.telemetry.currentSpeed);
            this.updateTelemetryHUD();
            return;
        }

        // ── Desired heading ──
        const targetAngle = Math.atan2(dx, dz) * (180 / Math.PI);

        // ── Angular difference (shortest path around circle) ──
        let angleDiff = targetAngle - this.robot.heading;
        while (angleDiff >  180) angleDiff -= 360;
        while (angleDiff < -180) angleDiff += 360;

        const angleAbs = Math.abs(angleDiff);

        if (angleAbs > 8) {
            // ── Rotating in place ──
            const maxRot  = this.robotTurnSpeed * dt;
            const rotStep = Math.sign(angleDiff) * Math.min(angleAbs, maxRot);
            this.robot.setHeading(this.robot.heading + rotStep);
            this.telemetry.currentSpeed = 0.5; // slow pivot visual speed
        } else {
            // ── Moving forward ──
            this.robot.setHeading(targetAngle);
            const stepDist = Math.min(distToWp, this.robotCruisingSpeed * dt);
            const newX = this.robot.position.x + (dx / distToWp) * stepDist;
            const newZ = this.robot.position.z + (dz / distToWp) * stepDist;
            this.robot.setPosition(newX, newZ);

            this.telemetry.currentSpeed        = this.robotCruisingSpeed;
            this.telemetry.distanceTraveled    += stepDist;
            this.telemetry.distanceRemaining   -= stepDist;
            this.telemetry.energyConsumed      += stepDist * this.navGraph.weights.alpha;
            this.telemetry.battery              = Math.max(0, this.telemetry.battery - stepDist * 0.06);

            // Record traveled trail (every few frames to keep geometry lean)
            this.traveledPoints.push(new THREE.Vector3(newX, 0.22, newZ));
            if (this.traveledPoints.length % 5 === 0) {
                this.renderTraveledPath();
            }
        }

        this.robot.update(dt, this.telemetry.currentSpeed);
        this.updateTelemetryHUD();
    }
}

// Export for browser
if (typeof window !== "undefined") {
    window.SimulationManager = SimulationManager;
}
