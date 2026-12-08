/**
 * EcoRoute: 3D Warehouse Simulation
 * Module: robot_model.js
 * Purpose: 3D Autonomous Mobile Robot (AMR) model, wheel animation, LiDAR turret, and kinematics.
 */

class RobotModel {
    constructor(scene) {
        this.scene = scene;
        this.mesh = null;
        this.wheels = [];
        this.lidarTurret = null;
        this.underglowLight = null;
        this.batteryIndicatorMesh = null;
        this.headlight = null;

        // Kinematic state
        this.position = new THREE.Vector3(-21, 0, 15); // Start at charging bay
        this.heading = 0; // degrees (0 = +Z)
        this.targetHeading = 0;
        this.speed = 0.0;
        this.batteryLevel = 100.0; // 0 - 100%
        this.isMoving = false;
        this.status = "IDLE"; // IDLE, NAVIGATING, OBSTACLE_DETECTED, REROUTING, CHARGING

        this.buildRobot();
    }

    buildRobot() {
        this.mesh = new THREE.Group();
        this.mesh.name = "AutonomousMobileRobot";

        // Dimensions of AMR: Width 1.4m, Height 0.65m, Length 1.8m
        const chassisW = 1.4;
        const chassisH = 0.55;
        const chassisL = 1.8;

        // 1. Lower Chassis (Dark Metallic Steel)
        const baseGeo = new THREE.BoxGeometry(chassisW, 0.25, chassisL);
        const baseMat = new THREE.MeshStandardMaterial({
            color: 0x1E293B,
            metalness: 0.8,
            roughness: 0.3
        });
        const base = new THREE.Mesh(baseGeo, baseMat);
        base.position.y = 0.28;
        base.castShadow = true;
        this.mesh.add(base);

        // 2. Upper Shell (Clean Industrial Safety Finish)
        const shellGeo = new THREE.BoxGeometry(chassisW * 0.92, chassisH * 0.55, chassisL * 0.88);
        const shellMat = new THREE.MeshStandardMaterial({
            color: 0x0284C7, // Vibrant Industrial Cyan
            metalness: 0.5,
            roughness: 0.4
        });
        const shell = new THREE.Mesh(shellGeo, shellMat);
        shell.position.y = 0.52;
        shell.castShadow = true;
        this.mesh.add(shell);

        // Front bumper with safety caution stripes
        const bumperGeo = new THREE.BoxGeometry(chassisW * 0.98, 0.15, 0.15);
        const bumperMat = new THREE.MeshStandardMaterial({
            color: 0xF59E0B, // Safety Amber
            metalness: 0.4,
            roughness: 0.5
        });
        const frontBumper = new THREE.Mesh(bumperGeo, bumperMat);
        frontBumper.position.set(0, 0.22, chassisL / 2 - 0.05);
        this.mesh.add(frontBumper);

        // 3. 4 Visible Wheels
        const wheelRadius = 0.22;
        const wheelThickness = 0.14;
        const wheelGeo = new THREE.CylinderGeometry(wheelRadius, wheelRadius, wheelThickness, 16);
        wheelGeo.rotateZ(Math.PI / 2); // align rotation axis along X
        const wheelMat = new THREE.MeshStandardMaterial({
            color: 0x0F172A,
            roughness: 0.8,
            metalness: 0.2
        });
        const rimMat = new THREE.MeshStandardMaterial({
            color: 0x94A3B8,
            metalness: 0.9,
            roughness: 0.2
        });

        const wheelOffsets = [
            [-chassisW / 2 - 0.05, 0.22, 0.55],   // Front-Left
            [chassisW / 2 + 0.05, 0.22, 0.55],    // Front-Right
            [-chassisW / 2 - 0.05, 0.22, -0.55],  // Rear-Left
            [chassisW / 2 + 0.05, 0.22, -0.55]    // Rear-Right
        ];

        this.wheels = [];
        wheelOffsets.forEach(([wx, wy, wz]) => {
            const wheelGroup = new THREE.Group();
            wheelGroup.position.set(wx, wy, wz);

            const tire = new THREE.Mesh(wheelGeo, wheelMat);
            tire.castShadow = true;
            wheelGroup.add(tire);

            // Hubcap
            const capGeo = new THREE.CylinderGeometry(wheelRadius * 0.5, wheelRadius * 0.5, wheelThickness + 0.02, 12);
            capGeo.rotateZ(Math.PI / 2);
            const cap = new THREE.Mesh(capGeo, rimMat);
            wheelGroup.add(cap);

            this.mesh.add(wheelGroup);
            this.wheels.push(wheelGroup);
        });

        // 4. LiDAR Turret (Top Puck)
        const lidarBaseGeo = new THREE.CylinderGeometry(0.2, 0.22, 0.12, 16);
        const lidarMat = new THREE.MeshStandardMaterial({ color: 0x334155, metalness: 0.7 });
        const lidarBase = new THREE.Mesh(lidarBaseGeo, lidarMat);
        lidarBase.position.set(0, 0.73, 0.1);
        this.mesh.add(lidarBase);

        const puckGeo = new THREE.CylinderGeometry(0.18, 0.18, 0.14, 16);
        const puckMat = new THREE.MeshStandardMaterial({
            color: 0x0F172A,
            emissive: 0x06B6D4,
            emissiveIntensity: 0.5
        });
        this.lidarTurret = new THREE.Mesh(puckGeo, puckMat);
        this.lidarTurret.position.set(0, 0.85, 0.1);
        this.mesh.add(this.lidarTurret);

        // LiDAR Laser Beam Scan Cone (visual cone)
        const scanGeo = new THREE.ConeGeometry(2.5, 5.0, 16, 1, true);
        scanGeo.rotateX(-Math.PI / 2);
        const scanMat = new THREE.MeshBasicMaterial({
            color: 0x06B6D4,
            transparent: true,
            opacity: 0.12,
            side: THREE.DoubleSide
        });
        this.scanCone = new THREE.Mesh(scanGeo, scanMat);
        this.scanCone.position.set(0, 0.85, 2.6);
        this.mesh.add(this.scanCone);

        // 5. Front Directional Headlights / Chevron
        const lightGeo = new THREE.BoxGeometry(0.3, 0.08, 0.05);
        const lightMat = new THREE.MeshBasicMaterial({ color: 0xE0F2FE });
        this.headlight = new THREE.Mesh(lightGeo, lightMat);
        this.headlight.position.set(0, 0.5, chassisL / 2 - 0.02);
        this.mesh.add(this.headlight);

        // 6. Battery Indicator Bar on Top
        const battBackGeo = new THREE.BoxGeometry(0.4, 0.04, 0.1);
        const battBackMat = new THREE.MeshBasicMaterial({ color: 0x0F172A });
        const battBack = new THREE.Mesh(battBackGeo, battBackMat);
        battBack.position.set(0, 0.7, -0.4);
        this.mesh.add(battBack);

        const battFillGeo = new THREE.BoxGeometry(0.36, 0.05, 0.08);
        this.batteryMat = new THREE.MeshBasicMaterial({ color: 0x10B981 });
        this.batteryIndicatorMesh = new THREE.Mesh(battFillGeo, this.batteryMat);
        this.batteryIndicatorMesh.position.set(0, 0.705, -0.4);
        this.mesh.add(this.batteryIndicatorMesh);

        // 7. Electric Cyan Underglow Lighting (Ground Glow)
        const glowGeo = new THREE.PlaneGeometry(chassisW * 1.5, chassisL * 1.4);
        const glowMat = new THREE.MeshBasicMaterial({
            color: 0x06B6D4,
            transparent: true,
            opacity: 0.35,
            side: THREE.DoubleSide
        });
        this.underglow = new THREE.Mesh(glowGeo, glowMat);
        this.underglow.rotation.x = -Math.PI / 2;
        this.underglow.position.y = 0.04;
        this.mesh.add(this.underglow);

        // Position robot at initial coordinates
        this.mesh.position.copy(this.position);
        this.scene.add(this.mesh);
    }

    setPosition(x, z) {
        this.position.x = x;
        this.position.z = z;
        this.mesh.position.set(x, 0, z);
    }

    setHeading(degrees) {
        this.heading = degrees;
        this.mesh.rotation.y = (degrees * Math.PI) / 180;
    }

    updateBattery(level) {
        this.batteryLevel = Math.max(0, Math.min(100, level));
        if (this.batteryLevel > 50) {
            this.batteryMat.color.setHex(0x10B981); // Green
        } else if (this.batteryLevel > 20) {
            this.batteryMat.color.setHex(0xF59E0B); // Amber
        } else {
            this.batteryMat.color.setHex(0xEF4444); // Red warning
        }
        this.batteryIndicatorMesh.scale.x = Math.max(0.05, this.batteryLevel / 100);
    }

    setWarningState(isWarning) {
        if (isWarning) {
            this.underglow.material.color.setHex(0xEF4444); // Danger red underglow
            this.scanCone.material.color.setHex(0xEF4444);
            this.status = "OBSTACLE_DETECTED";
        } else {
            this.underglow.material.color.setHex(0x06B6D4); // Normal cyan underglow
            this.scanCone.material.color.setHex(0x06B6D4);
        }
    }

    /**
     * Frame update for continuous animation: wheel rotation, lidar spin
     */
    update(deltaTime, linearSpeed) {
        // Spin LiDAR puck
        if (this.lidarTurret) {
            this.lidarTurret.rotation.y += deltaTime * 8.0;
        }

        // Spin wheels proportional to speed
        if (linearSpeed > 0.001) {
            const wheelSpinDelta = (linearSpeed / 0.22) * deltaTime * 3.5;
            this.wheels.forEach(w => {
                w.children[0].rotation.x += wheelSpinDelta;
            });
        }
    }
}

// Export for browser
if (typeof window !== "undefined") {
    window.RobotModel = RobotModel;
}
