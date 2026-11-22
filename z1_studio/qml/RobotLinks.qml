// One robot: a Model per URDF link, posed from Studio's forward kinematics (URDF frame, metres).
// ghost = the live arm's measured pose, drawn translucent and not pickable.
import QtQuick
import QtQuick3D
import Z1Studio
import Z1Studio.Core

Node {
    id: robot
    property bool ghost: false
    property int highlightDof: -1      // links moved by this dof glow
    property int activeDof: -1         // stronger glow while dragging

    Repeater3D {
        model: Studio.linkCount
        delegate: Model {
            id: link
            required property int index
            readonly property int linkIndex: index
            readonly property int dof: Studio.linkDof(index)
            readonly property bool hot: !robot.ghost && dof >= 0 && dof === robot.highlightDof
            readonly property bool active: !robot.ghost && dof >= 0 && dof === robot.activeDof

            visible: Studio.linkMesh(index) !== ""
            pickable: !robot.ghost && visible
            position: { Studio.revision; return Studio.linkPosition(index, robot.ghost) }
            rotation: { Studio.revision; return Studio.linkRotation(index, robot.ghost) }
            castsShadows: !robot.ghost
            receivesShadows: !robot.ghost

            geometry: MeshGeometry { source: Studio.linkMesh(link.index) }
            materials: PrincipledMaterial {
                vertexColorsEnabled: true
                baseColor: robot.ghost ? "#7fb2ff" : "white"
                opacity: robot.ghost ? 0.35 : 1.0
                alphaMode: robot.ghost ? PrincipledMaterial.Blend : PrincipledMaterial.Opaque
                depthDrawMode: robot.ghost ? Material.NeverDepthDraw : Material.OpaqueOnlyDepthDraw
                roughness: 0.42
                metalness: 0.05
                emissiveFactor: link.active ? Qt.vector3d(0.10, 0.32, 0.65)
                              : link.hot ? Qt.vector3d(0.05, 0.16, 0.34)
                              : Qt.vector3d(0, 0, 0)
            }
        }
    }
}
