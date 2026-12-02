import QtQuick
import QtQuick.Controls
import QtQuick.Layouts
import OpenArm
import "../components"

ScrollView {
    id: motorPage
    property int selectedJoint: 1
    clip: true
    contentWidth: availableWidth

    ColumnLayout {
        width: motorPage.availableWidth
        spacing: 12

        Text {
            text: "读取电机参数只查询双臂 EEPROM。未读到的值显示为 —。"
            color: Theme.muted
            font.pixelSize: 14
            wrapMode: Text.WordWrap
            Layout.fillWidth: true
        }

        Card {
            title: "连接"
            Layout.fillWidth: true

            CanFields {
                fieldsEnabled: console.canMaintain
                Layout.fillWidth: true
            }

            RowLayout {
                Layout.fillWidth: true
                ActionButton {
                    text: "读取电机参数"
                    tone: "primary"
                    enabled: console.canMaintain
                    onClicked: console.readMotors()
                }
                Text {
                    text: console.motorMessage
                    color: Theme.ink
                    font.pixelSize: 14
                    wrapMode: Text.WordWrap
                    Layout.fillWidth: true
                }
            }
            Text {
                visible: console.motorReport !== ""
                text: console.motorReport
                color: Theme.muted
                font.pixelSize: 12
                wrapMode: Text.WordWrap
                Layout.fillWidth: true
            }
        }

        Card {
            title: "单关节位置调试"
            Layout.fillWidth: true

            RowLayout {
                Layout.fillWidth: true
                ComboBox {
                    id: jogArm
                    model: ["左臂", "右臂"]
                    enabled: !console.jointJog.busy
                    onActivated: jogSafety.checked = false
                }
                ActionButton {
                    text: "开始关节调试"
                    tone: "primary"
                    enabled: console.canMaintain && jogSafety.checked
                    onClicked: console.startJointJog(jogArm.currentIndex === 0 ? "left" : "right",
                                                     jogSafety.checked, motorPage.selectedJoint)
                }
                ActionButton {
                    text: "停止调试"
                    enabled: console.jointJog.busy
                    onClicked: {
                        jogSafety.checked = false
                        console.jointJog.stop()
                    }
                }
                Item { Layout.fillWidth: true }
            }
            CheckBox {
                id: jogSafety
                text: "已核对 CAN 接口、清空运动范围，实体急停可用"
                onToggled: if (!checked) console.jointJog.stop()
            }
            Connections {
                target: console
                function onPageChanged() {
                    if (console.page !== "motors")
                        jogSafety.checked = false
                }
            }
            Text {
                text: console.jointJog.message + "。仅使能 J" + motorPage.selectedJoint + "，请托住其余关节。"
                color: Theme.muted
                wrapMode: Text.WordWrap
                Layout.fillWidth: true
            }
            Repeater {
                objectName: "jointJogControls"
                model: 7
                RowLayout {
                    id: jogRow
                    required property int index
                    property var angles: console.jointJog.rows[index] || null
                    Layout.fillWidth: true

                    RadioButton {
                        text: "J" + (jogRow.index + 1)
                        checked: motorPage.selectedJoint === jogRow.index + 1
                        enabled: !console.jointJog.busy
                        onClicked: {
                            if (motorPage.selectedJoint !== jogRow.index + 1)
                                jogSafety.checked = false
                            motorPage.selectedJoint = jogRow.index + 1
                        }
                    }
                    Slider {
                        id: jointSlider
                        Layout.fillWidth: true
                        enabled: console.jointJog.ready && jogSafety.checked && !!jogRow.angles
                        from: jogRow.angles ? jogRow.angles.lower : -1
                        to: jogRow.angles ? jogRow.angles.upper : 1
                        stepSize: 0.1
                        onMoved: console.jointJog.setTarget(jogRow.index, value)
                        Binding {
                            target: jointSlider
                            property: "value"
                            value: jogRow.angles ? jogRow.angles.target : 0
                            when: !jointSlider.pressed
                            restoreMode: Binding.RestoreNone
                        }
                    }
                    Text {
                        text: "目标 " + (console.jointJog.ready && jogRow.angles ? jointSlider.value.toFixed(1) + "°" : "—")
                        color: Theme.ink
                        Layout.preferredWidth: 84
                    }
                    Text {
                        text: "实测 " + (console.jointJog.ready && jogRow.angles ? jogRow.angles.actual.toFixed(1) + "°" : "—")
                        color: Theme.muted
                        Layout.preferredWidth: 84
                    }
                }
            }
        }

        Card {
            title: "实时关节角度"
            Layout.fillWidth: true
            Text {
                text: "运行遥操作、仿真或拖动示教 / 零重力后自动显示实测值（约 30 Hz）；停止后 0.5 秒显示超时。MoveIt 暂未接入。"
                color: Theme.muted
                font.pixelSize: 12
                wrapMode: Text.WordWrap
                Layout.fillWidth: true
            }
            Repeater {
                model: console.jointAngles.rows
                ColumnLayout {
                    required property var modelData
                    Layout.fillWidth: true
                    Text { text: modelData.side + " · " + modelData.status; color: Theme.ink; font.bold: true }
                    Flow {
                        Layout.fillWidth: true
                        spacing: 12
                        Repeater {
                            model: modelData.values
                            Text {
                                required property int index
                                required property string modelData
                                text: "J" + (index + 1) + "  " + modelData
                                color: Theme.ink
                                font.pixelSize: 12
                            }
                        }
                    }
                }
            }
        }

        Card {
            title: "关节参数"
            Layout.fillWidth: true
            Layout.preferredHeight: 360

            RowLayout {
                Layout.fillWidth: true
                ActionButton {
                    text: "左臂"
                    tone: console.motorSide === "left" ? "primary" : "normal"
                    onClicked: console.setMotorSide("left")
                }
                ActionButton {
                    text: "右臂"
                    tone: console.motorSide === "right" ? "primary" : "normal"
                    onClicked: console.setMotorSide("right")
                }
                Item { Layout.fillWidth: true }
            }

            Flickable {
                id: tableScroll
                Layout.fillWidth: true
                Layout.fillHeight: true
                contentWidth: table.implicitWidth
                contentHeight: height
                clip: true
                boundsBehavior: Flickable.StopAtBounds

                Column {
                    id: table
                    spacing: 0

                    Row {
                        spacing: 8
                        Repeater {
                            model: [
                                { label: "关节", w: 52 },
                                { label: "型号", w: 88 },
                                { label: "模式", w: 88 },
                                { label: "KT", w: 88 },
                                { label: "减速比", w: 88 },
                                { label: "极对数", w: 88 },
                                { label: "相电阻", w: 88 },
                                { label: "相电感", w: 88 },
                                { label: "磁链", w: 88 },
                                { label: "惯量", w: 88 },
                                { label: "阻尼", w: 88 },
                                { label: "位置上限", w: 88 },
                                { label: "速度上限", w: 88 },
                                { label: "力矩上限", w: 88 }
                            ]
                            Text {
                                required property var modelData
                                width: modelData.w
                                text: modelData.label
                                color: Theme.muted
                                font.pixelSize: 12
                                font.bold: true
                            }
                        }
                    }

                    ListView {
                        width: table.width
                        height: Math.max(120, tableScroll.height - 28)
                        clip: true
                        model: console.motors
                        spacing: 2

                        delegate: Rectangle {
                            required property string joint
                            required property string typeName
                            required property string modeName
                            required property string kt
                            required property string gear
                            required property string poles
                            required property string resistance
                            required property string inductance
                            required property string flux
                            required property string inertia
                            required property string damp
                            required property string pmax
                            required property string vmax
                            required property string tmax
                            width: table.width
                            height: 32
                            radius: 6
                            color: "#f8fafc"

                            Row {
                                anchors.fill: parent
                                anchors.leftMargin: 6
                                anchors.rightMargin: 6
                                spacing: 8
                                Text { width: 52; text: joint; color: Theme.ink; font.bold: true; anchors.verticalCenter: parent.verticalCenter }
                                Text { width: 88; text: typeName; color: Theme.ink; anchors.verticalCenter: parent.verticalCenter }
                                Text { width: 88; text: modeName; color: Theme.accent; anchors.verticalCenter: parent.verticalCenter }
                                Text { width: 88; text: kt; color: Theme.ink; anchors.verticalCenter: parent.verticalCenter }
                                Text { width: 88; text: gear; color: Theme.ink; anchors.verticalCenter: parent.verticalCenter }
                                Text { width: 88; text: poles; color: Theme.ink; anchors.verticalCenter: parent.verticalCenter }
                                Text { width: 88; text: resistance; color: Theme.ink; anchors.verticalCenter: parent.verticalCenter }
                                Text { width: 88; text: inductance; color: Theme.ink; anchors.verticalCenter: parent.verticalCenter }
                                Text { width: 88; text: flux; color: Theme.ink; anchors.verticalCenter: parent.verticalCenter }
                                Text { width: 88; text: inertia; color: Theme.ink; anchors.verticalCenter: parent.verticalCenter }
                                Text { width: 88; text: damp; color: Theme.ink; anchors.verticalCenter: parent.verticalCenter }
                                Text { width: 88; text: pmax; color: Theme.ink; anchors.verticalCenter: parent.verticalCenter }
                                Text { width: 88; text: vmax; color: Theme.ink; anchors.verticalCenter: parent.verticalCenter }
                                Text { width: 88; text: tmax; color: Theme.ink; anchors.verticalCenter: parent.verticalCenter }
                            }
                        }
                    }
                }
            }
        }
    }
}
