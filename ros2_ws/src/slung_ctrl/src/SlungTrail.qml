// Codex-generated visibility controls for the Gazebo trajectory overlays.
import QtQuick 2.9
import QtQuick.Controls 2.2
import QtQuick.Layouts 1.3

Item {
    anchors.fill: parent

    ButtonGroup { id: trailButtons }

    RowLayout {
        anchors.fill: parent
        anchors.leftMargin: 10
        anchors.rightMargin: 8
        spacing: 4

        Label {
            text: "Trail"
            font.bold: true
            Layout.fillWidth: true
        }

        Button {
            text: "On"
            checkable: true
            checked: SlungTrail.showTrail
            ButtonGroup.group: trailButtons
            leftPadding: 8
            rightPadding: 8
            Layout.preferredWidth: 48
            onClicked: SlungTrail.showTrail = true
        }

        Button {
            text: "Off"
            checkable: true
            checked: !SlungTrail.showTrail
            ButtonGroup.group: trailButtons
            leftPadding: 8
            rightPadding: 8
            Layout.preferredWidth: 52
            onClicked: SlungTrail.showTrail = false
        }

        Button {
            text: "Clear"
            leftPadding: 8
            rightPadding: 8
            Layout.preferredWidth: 74
            onClicked: SlungTrail.ClearTrail()
        }
    }
}
