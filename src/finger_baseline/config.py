LINEAR_IDS = ('S00','S01','S02','S03','S04','S05','S08','S09','S10','S11','S12','S13','S16','S17')
TEMPERATURE_MIN_C = -40.
TEMPERATURE_MAX_C = 150.
FINGERS = {
    'thumb': {'zh': '拇指', 'ids': ['S16','S17'], 'joints': ['DIP','PIP'], 'source_joints': ['PIP','MCP']},
    'index': {'zh': '食指', 'ids': ['S13','S12','S11'], 'joints': ['MCP','PIP','DIP']},
    'middle': {'zh': '中指', 'ids': ['S10','S09','S08'], 'joints': ['MCP','PIP','DIP']},
    'ring': {'zh': '无名指', 'ids': ['S05','S04','S03'], 'joints': ['MCP','PIP','DIP']},
    'pinky': {'zh': '小指', 'ids': ['S02','S01','S00'], 'joints': ['MCP','PIP','DIP']},
}
