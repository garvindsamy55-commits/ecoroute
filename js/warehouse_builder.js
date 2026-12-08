/**
 * EcoRoute: 3D Warehouse Simulation
 * Module: warehouse_builder.js
 * Purpose: Procedural construction of the 3D Isometric Industrial Warehouse.
 */

class WarehouseBuilder {
    constructor(scene) {
        this.scene = scene;
        this.rackMeshes = [];
        this.obstacleMeshes = new Map(); // id -> mesh group
        this.interactiveNodes = []; // for raycasting click
        this.initMaterials();
    }

    initMaterials() {
        // High quality, lightweight standard materials
        this.materials = {
            floor: new THREE.MeshStandardMaterial({
                color: 0x1E293B,
                roughness: 0.65,
                metalness: 0.15
            }),
            floorMarking: new THREE.MeshBasicMaterial({
                color: 0x38BDF8,
                transparent: true,
                opacity: 0.35
            }),
            aisleLine: new THREE.MeshBasicMaterial({
                color: 0xFACC15,
                transparent: true,
                opacity: 0.5
            }),
            wall: new THREE.MeshStandardMaterial({
                color: 0x0F172A,
                roughness: 0.8
            }),
            wallBase: new THREE.MeshStandardMaterial({
                color: 0x334155,
                metalness: 0.3
            }),
            rackFrameBlue: new THREE.MeshStandardMaterial({
                color: 0x1E40AF, // Industrial Blue
                roughness: 0.4,
                metalness: 0.6
            }),
            rackFrameOrange: new THREE.MeshStandardMaterial({
                color: 0xEA580C, // Safety Orange
                roughness: 0.4,
                metalness: 0.5
            }),
            shelfBeam: new THREE.MeshStandardMaterial({
                color: 0x475569,
                roughness: 0.5,
                metalness: 0.4
            }),
            boxBrown1: new THREE.MeshStandardMaterial({
                color: 0xC2884A, // Kraft cardboard
                roughness: 0.9
            }),
            boxBrown2: new THREE.MeshStandardMaterial({
                color: 0xA97138, // Darker cardboard
                roughness: 0.9
            }),
            boxBrown3: new THREE.MeshStandardMaterial({
                color: 0xDDB47F, // Light cardboard
                roughness: 0.9
            }),
            chargingPad: new THREE.MeshStandardMaterial({
                color: 0x064E3B,
                emissive: 0x10B981,
                emissiveIntensity: 0.4,
                roughness: 0.3
            }),
            stagingZone: new THREE.MeshStandardMaterial({
                color: 0x1F2937,
                roughness: 0.7
            }),
            hazardStripe: new THREE.MeshStandardMaterial({
                color: 0xF59E0B,
                roughness: 0.4
            }),
            obstacleBarrel: new THREE.MeshStandardMaterial({
                color: 0xEF4444, // Warning red
                emissive: 0xB91C1C,
                emissiveIntensity: 0.25,
                roughness: 0.3
            })
        };
    }

    buildWarehouse() {
        const warehouseGroup = new THREE.Group();
        warehouseGroup.name = "WarehouseRoot";

        // Dimensions
        const width = 56;  // X axis (-28 to +28)
        const length = 40; // Z axis (-20 to +20)

        // 1. Concrete Floor
        const floorGeo = new THREE.PlaneGeometry(width, length);
        const floor = new THREE.Mesh(floorGeo, this.materials.floor);
        floor.rotation.x = -Math.PI / 2;
        floor.receiveShadow = true;
        warehouseGroup.add(floor);

        // Grid lines overlay
        const gridHelper = new THREE.GridHelper(width, 28, 0x334155, 0x1E293B);
        gridHelper.position.y = 0.01;
        warehouseGroup.add(gridHelper);

        // 2. Boundary Safety Walls (Low-poly modern industrial open-top)
        this.buildPerimeterWalls(warehouseGroup, width, length);

        // 3. Storage Racks (6 Parallel Rows)
        this.buildStorageRacks(warehouseGroup);

        // 4. Logistics Zones (Charging Bay, Staging & Inbound, Outbound Shipping)
        this.buildLogisticsZones(warehouseGroup);

        // 5. Floor Markings & Aisle Guidelines
        this.buildFloorMarkings(warehouseGroup);

        this.scene.add(warehouseGroup);
        return warehouseGroup;
    }

    buildPerimeterWalls(parent, width, length) {
        const wallHeight = 2.4;
        const wallThick = 0.6;
        const halfW = width / 2;
        const halfL = length / 2;

        const wallConfigs = [
            // North wall
            { size: [width, wallHeight, wallThick], pos: [0, wallHeight / 2, -halfL] },
            // South wall
            { size: [width, wallHeight, wallThick], pos: [0, wallHeight / 2, halfL] },
            // West wall
            { size: [wallThick, wallHeight, length], pos: [-halfW, wallHeight / 2, 0] },
            // East wall
            { size: [wallThick, wallHeight, length], pos: [halfW, wallHeight / 2, 0] }
        ];

        wallConfigs.forEach(cfg => {
            const geo = new THREE.BoxGeometry(...cfg.size);
            const wall = new THREE.Mesh(geo, this.materials.wall);
            wall.position.set(...cfg.pos);
            wall.receiveShadow = true;
            parent.add(wall);

            // Safety baseboard stripe
            const stripeGeo = new THREE.BoxGeometry(cfg.size[0] * 1.002, 0.25, cfg.size[2] * 1.002);
            const stripe = new THREE.Mesh(stripeGeo, this.materials.hazardStripe);
            stripe.position.set(cfg.pos[0], 0.125, cfg.pos[2]);
            parent.add(stripe);
        });

        // Corner safety bollards
        const bollardGeo = new THREE.CylinderGeometry(0.3, 0.3, 1.2, 12);
        const corners = [
            [-halfW + 1, -halfL + 1],
            [halfW - 1, -halfL + 1],
            [-halfW + 1, halfL - 1],
            [halfW - 1, halfL - 1]
        ];
        corners.forEach(([cx, cz]) => {
            const bollard = new THREE.Mesh(bollardGeo, this.materials.hazardStripe);
            bollard.position.set(cx, 0.6, cz);
            parent.add(bollard);
        });
    }

    buildStorageRacks(parent) {
        // 6 Parallel Rack Rows: A, B, C, D, E, F
        const rackPositionsX = [-15, -9, -3, 3, 9, 15];
        const rackNames = ["RACK A", "RACK B", "RACK C", "RACK D", "RACK E", "RACK F"];
        const rackZ = 0; // centered in Z
        const rackLength = 26; // spans from Z = -13 to +13
        const rackWidth = 2.2;
        const rackHeight = 5.2;

        rackPositionsX.forEach((rx, idx) => {
            const frameMat = (idx % 2 === 0) ? this.materials.rackFrameBlue : this.materials.rackFrameOrange;
            const rackGroup = this.createSingleRackRow(rx, rackZ, rackWidth, rackLength, rackHeight, frameMat, rackNames[idx]);
            parent.add(rackGroup);
            this.rackMeshes.push(rackGroup);
        });
    }

    createSingleRackRow(cx, cz, width, length, height, frameMat, label) {
        const group = new THREE.Group();
        group.position.set(cx, 0, cz);

        const numBays = 5; // 5 structural sections along Z
        const baySpacing = length / numBays;
        const startZ = -length / 2;
        const halfW = width / 2;

        // 1. Vertical Upright Steel Columns
        const uprightGeo = new THREE.BoxGeometry(0.18, height, 0.18);
        for (let i = 0; i <= numBays; i++) {
            const z = startZ + i * baySpacing;
            // Left column
            const colL = new THREE.Mesh(uprightGeo, frameMat);
            colL.position.set(-halfW, height / 2, z);
            colL.castShadow = true;
            group.add(colL);

            // Right column
            const colR = new THREE.Mesh(uprightGeo, frameMat);
            colR.position.set(halfW, height / 2, z);
            colR.castShadow = true;
            group.add(colR);

            // Diagonal cross bracing between uprights
            const braceGeo = new THREE.BoxGeometry(width, 0.08, 0.08);
            const brace1 = new THREE.Mesh(braceGeo, frameMat);
            brace1.position.set(0, height * 0.45, z);
            group.add(brace1);
            const brace2 = new THREE.Mesh(braceGeo, frameMat);
            brace2.position.set(0, height * 0.85, z);
            group.add(brace2);
        }

        // 2. Horizontal Shelf Tiers & Decking (3 levels)
        const levels = [1.2, 2.6, 4.0];
        const beamGeo = new THREE.BoxGeometry(0.12, 0.12, length);
        const deckGeo = new THREE.BoxGeometry(width - 0.2, 0.08, length);

        levels.forEach(yLevel => {
            // Front & Back beams
            const beamF = new THREE.Mesh(beamGeo, this.materials.shelfBeam);
            beamF.position.set(-halfW, yLevel, 0);
            group.add(beamF);

            const beamB = new THREE.Mesh(beamGeo, this.materials.shelfBeam);
            beamB.position.set(halfW, yLevel, 0);
            group.add(beamB);

            // Mesh / Decking plate
            const deck = new THREE.Mesh(deckGeo, this.materials.shelfBeam);
            deck.position.set(0, yLevel - 0.04, 0);
            deck.receiveShadow = true;
            group.add(deck);

            // 3. Cardboard Boxes placed on shelves
            this.populateBoxes(group, halfW, length, yLevel, label);
        });

        // 4. Overhead Rack Label Billboard
        const labelSprite = this.createRackLabelSprite(label);
        labelSprite.position.set(0, height + 0.6, -length / 2);
        group.add(labelSprite);

        return group;
    }

    populateBoxes(group, halfW, length, yLevel, rackLabel) {
        const boxMats = [this.materials.boxBrown1, this.materials.boxBrown2, this.materials.boxBrown3];
        const startZ = -length / 2 + 1.2;
        const endZ = length / 2 - 1.2;
        const stepZ = 1.6;

        let boxCount = 0;
        for (let z = startZ; z <= endZ; z += stepZ) {
            // Randomly fill shelf slots (some empty slots for realism)
            if (Math.random() > 0.12) {
                const bw = 0.7 + Math.random() * 0.3;
                const bh = 0.5 + Math.random() * 0.4;
                const bl = 0.9 + Math.random() * 0.4;
                const bGeo = new THREE.BoxGeometry(bw, bh, bl);
                const mat = boxMats[Math.floor(Math.random() * boxMats.length)];

                // Offset slightly on left/right side of rack
                const sideOffset = (Math.random() > 0.5 ? 0.35 : -0.35);
                const box = new THREE.Mesh(bGeo, mat);
                box.position.set(sideOffset, yLevel + bh / 2, z + (Math.random() - 0.5) * 0.2);
                box.castShadow = true;
                box.receiveShadow = true;
                group.add(box);
                boxCount++;
            }
        }
    }

    createRackLabelSprite(text) {
        const canvas = document.createElement("canvas");
        canvas.width = 256;
        canvas.height = 80;
        const ctx = canvas.getContext("2d");

        // Background badge
        ctx.fillStyle = "#1E293B";
        ctx.strokeStyle = "#38BDF8";
        ctx.lineWidth = 4;
        ctx.beginPath();
        ctx.roundRect(8, 8, 240, 64, 12);
        ctx.fill();
        ctx.stroke();

        // Text
        ctx.font = "bold 28px sans-serif";
        ctx.fillStyle = "#38BDF8";
        ctx.textAlign = "center";
        ctx.textBaseline = "middle";
        ctx.fillText(text, 128, 40);

        const texture = new THREE.CanvasTexture(canvas);
        const spriteMat = new THREE.SpriteMaterial({ map: texture, transparent: true });
        const sprite = new THREE.Sprite(spriteMat);
        sprite.scale.set(3.2, 1.0, 1.0);
        return sprite;
    }

    buildLogisticsZones(parent) {
        // A. Charging Station (-21, 0, 15)
        const chargeGroup = new THREE.Group();
        chargeGroup.position.set(-21, 0.02, 15);

        // Glowing floor plate
        const padGeo = new THREE.BoxGeometry(4.2, 0.05, 4.2);
        const pad = new THREE.Mesh(padGeo, this.materials.chargingPad);
        chargeGroup.add(pad);

        // Charging kiosk tower
        const kioskGeo = new THREE.BoxGeometry(0.8, 2.2, 0.5);
        const kiosk = new THREE.Mesh(kioskGeo, this.materials.wallBase);
        kiosk.position.set(-1.6, 1.1, 0);
        chargeGroup.add(kiosk);

        // Glowing charging symbol / LED
        const ledGeo = new THREE.BoxGeometry(0.2, 0.4, 0.1);
        const ledMat = new THREE.MeshBasicMaterial({ color: 0x10B981 });
        const led = new THREE.Mesh(ledGeo, ledMat);
        led.position.set(-1.18, 1.6, 0);
        chargeGroup.add(led);

        // Zone label
        const chargeLabel = this.createRackLabelSprite("⚡ CHARGING BAY");
        chargeLabel.position.set(0, 2.8, 0);
        chargeGroup.add(chargeLabel);

        parent.add(chargeGroup);

        // B. Staging / Inbound Bay (-21, 0, -15)
        const stagingGroup = new THREE.Group();
        stagingGroup.position.set(-21, 0.02, -15);
        const stagePadGeo = new THREE.BoxGeometry(5.0, 0.04, 5.0);
        const stagePad = new THREE.Mesh(stagePadGeo, this.materials.stagingZone);
        stagingGroup.add(stagePad);

        const stageLabel = this.createRackLabelSprite("📦 INBOUND STAGING");
        stageLabel.position.set(0, 2.8, 0);
        stagingGroup.add(stageLabel);
        parent.add(stagingGroup);

        // C. Shipping Bay (+21, 0, 15)
        const shipGroup = new THREE.Group();
        shipGroup.position.set(21, 0.02, 15);
        const shipPad = new THREE.Mesh(stagePadGeo, this.materials.stagingZone);
        shipGroup.add(shipPad);

        const shipLabel = this.createRackLabelSprite("🚚 OUTBOUND DOCK");
        shipLabel.position.set(0, 2.8, 0);
        shipGroup.add(shipLabel);
        parent.add(shipGroup);
    }

    buildFloorMarkings(parent) {
        // Yellow safety border along aisles
        const aisleX = [-21, -12, -6, 0, 6, 12, 21];
        const lineMat = this.materials.aisleLine;

        // Longitudinals
        aisleX.forEach(x => {
            const lineGeo = new THREE.PlaneGeometry(0.12, 34);
            const lineL = new THREE.Mesh(lineGeo, lineMat);
            lineL.rotation.x = -Math.PI / 2;
            lineL.position.set(x - 1.2, 0.015, 0);
            parent.add(lineL);

            const lineR = new THREE.Mesh(lineGeo, lineMat);
            lineR.rotation.x = -Math.PI / 2;
            lineR.position.set(x + 1.2, 0.015, 0);
            parent.add(lineR);
        });
    }

    /**
     * Spawn or toggle a 3D obstacle (warning barrel stack / pallet blockage)
     */
    addObstacleMesh(id, x, z) {
        if (this.obstacleMeshes.has(id)) return;

        const obsGroup = new THREE.Group();
        obsGroup.position.set(x, 0, z);

        // Warning barrel
        const barrelGeo = new THREE.CylinderGeometry(0.55, 0.55, 1.2, 16);
        const barrel = new THREE.Mesh(barrelGeo, this.materials.obstacleBarrel);
        barrel.position.y = 0.6;
        barrel.castShadow = true;
        obsGroup.add(barrel);

        // Safety stripes on barrel
        const stripeGeo = new THREE.CylinderGeometry(0.56, 0.56, 0.2, 16);
        const stripeMat = new THREE.MeshBasicMaterial({ color: 0xFACC15 });
        const stripe1 = new THREE.Mesh(stripeGeo, stripeMat);
        stripe1.position.y = 0.8;
        obsGroup.add(stripe1);
        const stripe2 = new THREE.Mesh(stripeGeo, stripeMat);
        stripe2.position.y = 0.4;
        obsGroup.add(stripe2);

        // Pulsating glowing red ring on floor
        const ringGeo = new THREE.RingGeometry(0.7, 1.1, 24);
        const ringMat = new THREE.MeshBasicMaterial({
            color: 0xEF4444,
            transparent: true,
            opacity: 0.8,
            side: THREE.DoubleSide
        });
        const ring = new THREE.Mesh(ringGeo, ringMat);
        ring.rotation.x = -Math.PI / 2;
        ring.position.y = 0.03;
        obsGroup.add(ring);
        obsGroup.ring = ring;

        this.scene.add(obsGroup);
        this.obstacleMeshes.set(id, obsGroup);
        return obsGroup;
    }

    removeObstacleMesh(id) {
        const obs = this.obstacleMeshes.get(id);
        if (obs) {
            this.scene.remove(obs);
            this.obstacleMeshes.delete(id);
        }
    }

    clearAllObstacles() {
        this.obstacleMeshes.forEach(obs => {
            this.scene.remove(obs);
        });
        this.obstacleMeshes.clear();
    }
}

// Export for browser
if (typeof window !== "undefined") {
    window.WarehouseBuilder = WarehouseBuilder;
}
