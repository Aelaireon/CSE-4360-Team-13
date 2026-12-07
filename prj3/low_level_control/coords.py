from low_level_control.xyDrawController import XYDrawController
DC = XYDrawController()

draw = [
    [1,0,0,0,0],
    [0,1,0,0,0],
    [0,0,1,0,0],
    [0,0,0,1,0],
    [0,0,0,0,1]
]

x_coord = []
y_coord = []
coords = [x_coord, y_coord]

for x in range(len(draw)):
    for y in range(len(draw[x])):
        if(draw[x][y] == 1):
            coords[x][y] = [x][y]

n = len(coords) - 1
while n > 0:
    d = len(coords[n]) - 1
    while d > 0:
        x = coords[n][d]
        y = coords[n][d]
        DC.goto(x, y, True, 0.1, True)
        d-=1
    n-=1
        
    
