// 3D view: the Z1 on its rail, an orbit camera, and joint dragging.
//
// Mouse
//   left on a part     drag its joint (rotation follows the pointer around the joint; the rail
//                      carriage slides along its axis)
//   left on empty/base orbit          right / middle   pan          wheel   zoom
import QtQuick
import QtQuick3D
import QtQuick3D.Helpers
import Z1Studio.Core

Item {
    id: root
    property int selectedDof: 1
    property int hoverDof: -1
    readonly property int dragDof: drag.dof
    signal dofPicked(int dof)

    // ---------------------------------------------------------------- scene
    View3D {
        id: view
        anchors.fill: parent
        camera: cam
        environment: SceneEnvironment {
            clearColor: "#1a1c21"
            backgroundMode: SceneEnvironment.Color
            antialiasingMode: SceneEnvironment.MSAA
            antialiasingQuality: SceneEnvironment.High
        }

        Node {
            id: orbit
            property real yaw: 35
            property real pitch: -22
            property real distance: 190
            position: Qt.vector3d(0, 32, 0)
            eulerRotation: Qt.vector3d(pitch, yaw, 0)
            PerspectiveCamera {
                id: cam
                z: orbit.distance
                fieldOfView: 38
                clipNear: 1
                clipFar: 10000
            }
        }

        DirectionalLight {
            eulerRotation: Qt.vector3d(-55, 35, 0)
            brightness: 1.1
            castsShadow: true
            shadowMapQuality: Light.ShadowMapQualityHigh
            shadowFactor: 45
        }
        DirectionalLight { eulerRotation: Qt.vector3d(-15, -150, 0); brightness: 0.45 }
        DirectionalLight { eulerRotation: Qt.vector3d(70, 0, 0); brightness: 0.15 }

        // floor: 10 cm grid, 4 m across
        Model {
            eulerRotation.x: -90
            geometry: GridGeometry {
                horizontalLines: 41
                verticalLines: 41
                horizontalStep: 10
                verticalStep: 10
            }
            materials: PrincipledMaterial { baseColor: "#33363d"; lighting: PrincipledMaterial.NoLighting }
        }
        Model {
            source: "#Rectangle"
            eulerRotation.x: -90
            y: -0.05
            scale: Qt.vector3d(4, 4, 1)
            receivesShadows: true
            materials: PrincipledMaterial { baseColor: "#202227"; roughness: 1 }
        }

        // URDF frame (Z up, metres) -> scene (Y up, centimetres)
        Node {
            id: urdf
            eulerRotation.x: -90
            scale: Qt.vector3d(100, 100, 100)
            RobotLinks {
                highlightDof: drag.dof >= 0 ? -1 : root.hoverDof
                activeDof: drag.dof
            }
            RobotLinks {
                ghost: true
                visible: Studio.linkAlive
            }
        }
    }

    // ---------------------------------------------------------------- input
    QtObject {
        id: drag
        property int dof: -1
        property string mode: ""        // "arc" | "linear" | "orbit" | "pan"
        property real startValue: 0
        property real x0: 0
        property real y0: 0
        property real lastAngle: 0
        property real accum: 0
        property real sign: 1
        property point pivot: Qt.point(0, 0)
        property vector2d perUnit: Qt.vector2d(0, 0)   // screen px per rad (or per m)
        property real yaw0: 0
        property real pitch0: 0
        property vector3d pos0: Qt.vector3d(0, 0, 0)
    }

    function toScreen(pUrdf) {
        return view.mapFrom3DScene(urdf.mapPositionToScene(pUrdf))
    }

    function pickDof(x, y) {
        const r = view.pick(x, y)
        if (!r.objectHit || r.objectHit.linkIndex === undefined)
            return { dof: -1, hit: null }
        return { dof: Studio.linkDof(r.objectHit.linkIndex), hit: r.scenePosition }
    }

    function beginJointDrag(dof, x, y, hitScene) {
        drag.dof = dof
        drag.startValue = Studio.dofTarget(dof)
        drag.x0 = x
        drag.y0 = y
        const hit = urdf.mapPositionFromScene(hitScene)
        const axis = Studio.dofAxis(dof)
        if (Studio.dofPrismatic(dof)) {
            const a = toScreen(hit), b = toScreen(hit.plus(axis.times(0.05)))
            drag.perUnit = Qt.vector2d((b.x - a.x) / 0.05, (b.y - a.y) / 0.05)
            drag.mode = "linear"
            return
        }
        const pivot = Studio.dofPivot(dof)
        const pv = toScreen(pivot)
        const axisScene = urdf.mapDirectionToScene(axis).normalized()
        const facing = axisScene.dotProduct(cam.forward)
        const fromPivot = Math.hypot(x - pv.x, y - pv.y)
        if (Math.abs(facing) > 0.35 && fromPivot > 18) {
            // Axis points at/away from the camera: the part turns like a dial under the pointer.
            drag.mode = "arc"
            drag.pivot = Qt.point(pv.x, pv.y)
            drag.sign = facing > 0 ? 1 : -1
            drag.lastAngle = Math.atan2(y - pv.y, x - pv.x)
            drag.accum = 0
            return
        }
        // Axis seen edge-on: move along the direction the grabbed point would travel.
        const lever = hit.minus(pivot)
        const radial = lever.minus(axis.times(lever.dotProduct(axis)))
        const tangent = axis.crossProduct(radial)          // velocity of the point per rad/s
        const a = toScreen(hit), b = toScreen(hit.plus(tangent.times(0.05)))
        drag.perUnit = Qt.vector2d((b.x - a.x) / 0.05, (b.y - a.y) / 0.05)
        if (drag.perUnit.length() < 40)                   // grabbed right at the axis
            drag.perUnit = Qt.vector2d(120, 0)
        drag.mode = "linear"
    }

    function endDrag() {
        if (drag.dof >= 0)
            Studio.stopDof(drag.dof)
        drag.dof = -1
        drag.mode = ""
    }

    function moveJointDrag(x, y) {
        let v = drag.startValue
        if (drag.mode === "arc") {
            const ang = Math.atan2(y - drag.pivot.y, x - drag.pivot.x)
            let d = ang - drag.lastAngle
            if (d > Math.PI) d -= 2 * Math.PI
            if (d < -Math.PI) d += 2 * Math.PI
            drag.accum += d
            drag.lastAngle = ang
            v += drag.sign * drag.accum
        } else {
            const p = drag.perUnit
            v += ((x - drag.x0) * p.x + (y - drag.y0) * p.y) / (p.x * p.x + p.y * p.y)
        }
        Studio.dragDofTo(drag.dof, v)
    }

    MouseArea {
        id: mouse
        anchors.fill: parent
        hoverEnabled: true
        acceptedButtons: Qt.LeftButton | Qt.RightButton | Qt.MiddleButton
        cursorShape: drag.dof >= 0 ? Qt.ClosedHandCursor
                   : root.hoverDof >= 0 ? Qt.OpenHandCursor : Qt.ArrowCursor

        onPressed: (e) => {
            root.forceActiveFocus()
            drag.x0 = e.x
            drag.y0 = e.y
            if (e.button === Qt.LeftButton) {
                const p = pickDof(e.x, e.y)
                if (p.dof >= 0 && !Studio.inputLocked) {
                    beginJointDrag(p.dof, e.x, e.y, p.hit)
                    root.dofPicked(p.dof)
                    return
                }
                drag.mode = "orbit"
                drag.yaw0 = orbit.yaw
                drag.pitch0 = orbit.pitch
            } else {
                drag.mode = "pan"
                drag.pos0 = orbit.position
            }
        }
        onPositionChanged: (e) => {
            if (!pressed) {
                root.hoverDof = pickDof(e.x, e.y).dof
                return
            }
            if (drag.dof >= 0) {
                moveJointDrag(e.x, e.y)
            } else if (drag.mode === "orbit") {
                orbit.yaw = drag.yaw0 - (e.x - drag.x0) * 0.4
                orbit.pitch = Math.max(-89, Math.min(89, drag.pitch0 - (e.y - drag.y0) * 0.4))
            } else if (drag.mode === "pan") {
                const k = orbit.distance / 600
                const right = cam.right, up = cam.up
                orbit.position = drag.pos0.plus(right.times(-(e.x - drag.x0) * k))
                                          .plus(up.times((e.y - drag.y0) * k))
            }
        }
        onReleased: endDrag()
        onCanceled: endDrag()   // e.g. the window lost focus mid-drag
        onExited: if (!pressed) root.hoverDof = -1
        onWheel: (w) => {
            orbit.distance = Math.max(30, Math.min(900, orbit.distance * Math.pow(0.9985, w.angleDelta.y)))
        }
        onDoubleClicked: (e) => {
            if (pickDof(e.x, e.y).dof < 0)
                root.resetCamera()
        }
    }

    // Window coordinates of a point on a link, halfway to its child link (for the UI self-test).
    function linkScreenPoint(link, child, t) {
        const a = Studio.linkPosition(link), b = Studio.linkPosition(child)
        const p = toScreen(a.plus(b.minus(a).times(t)))
        return root.mapToItem(null, p.x, p.y)
    }

    function resetCamera() {
        orbit.yaw = 35
        orbit.pitch = -22
        orbit.distance = 190
        orbit.position = Qt.vector3d(0, 32, 0)
    }

    // ---------------------------------------------------------------- HUD: value of the joint in hand
    Rectangle {
        visible: drag.dof >= 0 || root.hoverDof >= 0
        readonly property int d: drag.dof >= 0 ? drag.dof : root.hoverDof
        x: Math.min(mouse.mouseX + 18, root.width - width - 8)
        y: Math.max(mouse.mouseY - height - 10, 8)
        width: hud.implicitWidth + 16
        height: hud.implicitHeight + 10
        radius: 4
        color: "#cc111318"
        border.color: "#3d7bd9"
        Text {
            id: hud
            anchors.centerIn: parent
            color: "white"
            font.pixelSize: 12
            text: {
                Studio.revision
                Language.code
                const d = parent.d
                if (d < 0) return ""
                const v = Studio.dofValue(d)
                const lim = Studio.dofPrismatic(d)
                    ? `${(Studio.dofMin(d) * 1000).toFixed(0)} … ${(Studio.dofMax(d) * 1000).toFixed(0)} mm`
                    : `${(Studio.dofMin(d) * 180 / Math.PI).toFixed(0)}° … ${(Studio.dofMax(d) * 180 / Math.PI).toFixed(0)}°`
                const val = Studio.dofPrismatic(d) ? `${(v * 1000).toFixed(1)} mm`
                                                   : `${(v * 180 / Math.PI).toFixed(1)}°`
                return `<b>${Studio.dofName(d)}</b>  ${val}  <span style="color:#8a93a3">(${lim})</span>`
            }
            textFormat: Text.StyledText
        }
    }
}
