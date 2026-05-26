import QtQuick
import QtPositioning

Item {
    id: _root

    property var    map
    property bool   active: false

    signal polygonDrawn(var coordinates)

    property var    _vertices: []

    anchors.fill: parent

    function addVertex(coord) {
        if (!coord || !coord.isValid) return
        _vertices.push(coord)
    }

    function clear() {
        _vertices = []
    }

    function finishPolygon() {
        if (_vertices.length >= 3) {
            var coords = _vertices.slice()
            _vertices = []
            polygonDrawn(coords)
        } else {
            _vertices = []
        }
    }

    function cancel() {
        _vertices = []
        active = false
    }

    signal visualsCleared()

    onActiveChanged: {
        if (!active) {
            _vertices = []
            visualsCleared()
        }
    }
}
