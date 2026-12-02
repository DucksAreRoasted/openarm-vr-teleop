import QtQuick
import QtQuick.Controls
import QtQuick.Layouts
import OpenArm
import "../components"

ScrollView {
    id: page
    clip: true
    contentWidth: availableWidth
    ColumnLayout {
        width: page.availableWidth
        Card {
            title: "双臂限位标定"
            Layout.fillWidth: true
            Flow {
                spacing: 8
                Layout.fillWidth: true
                enabled: console.canMaintain
                ActionButton { text: "右臂 V1 七轴标零"; onClicked: console.startLimits("right") }
                ActionButton { text: "左臂镜像标零预览"; onClicked: console.startLimits("left") }
                ActionButton { text: "双臂全部回零"; onClicked: console.startLimits("home") }
            }
            Text {
                text: console.limitStation.status
                visible: text.length > 0
                wrapMode: Text.WrapAnywhere
                Layout.fillWidth: true
                color: Theme.ink
            }
        }
    }
}
