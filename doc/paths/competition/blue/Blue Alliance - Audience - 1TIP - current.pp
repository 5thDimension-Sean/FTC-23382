{
  "version": "2.0.0",
  "timestamp": "2026-12-19T18:58:38.432Z",
  "startPoint": {
    "x": 111,
    "y": 137,
    "locked": false,
    "headingDeg": 270
  },
  "lines": [
    {
      "id": "line-mxuq9jft-mf8at0",
      "color": "#4e79a7",
      "name": "Collect Garden Pollen",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 1000,
      "waitBeforeName": "",
      "waitAfterName": "",
      "kind": "atomic",
      "endPoint": {
        "x": 133,
        "y": 137
      },
      "controlPoints": [],
      "heading": {
        "type": "constant",
        "reverse": true,
        "degrees": 0,
        "startDeg": 180,
        "endDeg": 180,
        "piecewiseHeading": {
          "segments": [
            {
              "startProgress": 0,
              "endProgress": 1,
              "interpolationType": "linear",
              "reversed": false,
              "parameters": {
                "startDeg": 180,
                "endDeg": 180
              }
            }
          ]
        }
      }
    },
    {
      "id": "line-mxuqfdtl-vbfa0i",
      "color": "#f28e2b",
      "name": "Return / Shot Check?",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": "",
      "kind": "atomic",
      "endPoint": {
        "x": 111,
        "y": 137
      },
      "controlPoints": [],
      "heading": {
        "type": "tangential",
        "reverse": true
      }
    },
    {
      "id": "line-mxur3omn-opt0ab",
      "color": "#e15759",
      "name": "Direct Park",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": "",
      "kind": "atomic",
      "endPoint": {
        "x": 135.1,
        "y": 54
      },
      "controlPoints": [],
      "heading": {
        "type": "linear",
        "reverse": true,
        "degrees": 180,
        "startDeg": 0,
        "endDeg": 270,
        "piecewiseHeading": {
          "segments": [
            {
              "startProgress": 0,
              "endProgress": 1,
              "interpolationType": "linear",
              "reversed": false,
              "parameters": {
                "startDeg": 180,
                "endDeg": 180
              }
            }
          ]
        }
      }
    }
  ],
  "shapes": [
    {
      "id": "biobuzz-red-hive",
      "name": "Red HIVE",
      "vertices": [
        {
          "x": 46,
          "y": 50
        },
        {
          "x": 48.6,
          "y": 50
        },
        {
          "x": 48.6,
          "y": 91.4
        },
        {
          "x": 46,
          "y": 91.4
        }
      ],
      "color": "#dc2626",
      "fillColor": "#ff6b6b"
    },
    {
      "id": "biobuzz-blue-hive",
      "name": "Blue HIVE",
      "vertices": [
        {
          "x": 96.5,
          "y": 91.4
        },
        {
          "x": 93.9,
          "y": 91.4
        },
        {
          "x": 93.9,
          "y": 50
        },
        {
          "x": 96.5,
          "y": 50
        }
      ],
      "color": "#2563eb",
      "fillColor": "#60a5fa"
    },
    {
      "id": "biobuzz-flower-top",
      "name": "Scoring-Side FLOWER",
      "vertices": [
        {
          "x": 43.4,
          "y": 141.5
        },
        {
          "x": 50.1,
          "y": 141.5
        },
        {
          "x": 50.1,
          "y": 139.4
        },
        {
          "x": 46.75,
          "y": 137.7
        },
        {
          "x": 43.4,
          "y": 139.4
        }
      ],
      "color": "#dc2626",
      "fillColor": "#ff6b6b"
    },
    {
      "id": "biobuzz-flower-right",
      "name": "Blue Alliance FLOWER",
      "vertices": [
        {
          "x": 141.5,
          "y": 98.1
        },
        {
          "x": 139.4,
          "y": 98.1
        },
        {
          "x": 137.7,
          "y": 94.75
        },
        {
          "x": 139.4,
          "y": 91.4
        },
        {
          "x": 141.5,
          "y": 91.4
        }
      ],
      "color": "#2563eb",
      "fillColor": "#60a5fa"
    },
    {
      "id": "biobuzz-flower-bottom",
      "name": "Audience-Side FLOWER",
      "vertices": [
        {
          "x": 91.15,
          "y": 0
        },
        {
          "x": 97.8,
          "y": 0
        },
        {
          "x": 97.8,
          "y": 2.1
        },
        {
          "x": 94.5,
          "y": 3.8
        },
        {
          "x": 91.15,
          "y": 2.1
        }
      ],
      "color": "#2563eb",
      "fillColor": "#60a5fa"
    },
    {
      "id": "biobuzz-flower-left",
      "name": "Red Alliance FLOWER",
      "vertices": [
        {
          "x": 0,
          "y": 50.35
        },
        {
          "x": 2.1,
          "y": 50.35
        },
        {
          "x": 3.8,
          "y": 47
        },
        {
          "x": 2.1,
          "y": 43.65
        },
        {
          "x": 0,
          "y": 43.65
        }
      ],
      "color": "#dc2626",
      "fillColor": "#ff6b6b"
    }
  ],
  "sequence": [
    {
      "kind": "path",
      "lineId": "line-mxuq9jft-mf8at0"
    },
    {
      "kind": "path",
      "lineId": "line-mxuqfdtl-vbfa0i"
    },
    {
      "kind": "path",
      "lineId": "line-mxur3omn-opt0ab"
    }
  ],
  "fieldPoints": [],
  "robot": {
    "forwardVelocity": 80.4866,
    "strafeVelocity": 66.2776,
    "aVelocity": 3.141592653589793,
    "kFriction": 0.1,
    "rLength": 21.57,
    "rWidth": 13.44,
    "drivetrainOffsetX": -2.97,
    "drivetrainOffsetY": 0,
    "safetyMargin": 1,
    "maxAcceleration": 50,
    "maxDeceleration": 50
  },
  "activePaths": []
}
