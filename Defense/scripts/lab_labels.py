"""Numbers and names of the blocks, the same in the diagram and in the text of a lab PDF: (kind, text in the block, label, side, number)"""
CAL = [('Loop', '', 'repeat\n100 times', 'r', None), ('Function', 'gd = gd +', 'add the\ngyro value', 't', None),
       ('Timer', '10', '10 ms', 'l', None), ('Function', 'g_gd = gd', 'mean =\ngyro offset', 'b', 2)]

LAB13 = [('InitialNode', '', 'start', 'r', None), ('TrikV62ClearEncoder', '', 'clear encoders', 'r', None),
         ('TrikRemoveFile', 'trajectory', 'remove the old log', 'r', None), ('Function', 'P02 = 0.0', 'filter start values:\nP, Q, R', 'r', 1)] + CAL + [
    ('Function', 'threshold = ', 'settings:\nrobot, poses,\ngains', 'b', 3), ('PreconditionalLoop', 'i < ', 'for every\npose', 't', 4),
    ('PreconditionalLoop', 'eps_th', 'until pose\nreached', 't', 5), ('Function', 'gyroscope[2] - g_gd', 'gyro\ncourse', 'b', 6),
    ('Function', 'theta_l = encoder4', 'odometry', 't', 7), ('Function', 'ds = path - prev_path', 'Kalman\nfilter', 'b', 8),
    ('Function', 'bearing =atan2', 'distance\nand angles', 'b', 9), ('IfBlock', '', 'point\nreached?', 't', 10),
    ('Function', '-- control calc', 'drive:\ncontrol law', 't', 11), ('Function', '-- turn on the spot', 'turn on\nthe spot', 'b', 12),
    ('FiBlock', '', '', 'b', None), ('Function', 'str = str .. theta_l', 'log line', 'b', 13),
    ('TrikV6EnginesForward', 'M3', 'right\nmotor M3', 'b', 14), ('TrikV6EnginesForward', 'M4', 'left\nmotor M4', 'b', 14),
    ('Timer', '5', 'wait 5 ms', 't', None), ('Function', 'i = i +1', 'next pose', 'r', 15),
    ('TrikV6EnginesStop', '', 'motors off', 'l', 16), ('TrikWriteToFile', '', 'write the log', 'l', 17), ('FinalNode', '', 'end', 'l', None)]

LAB14 = [('InitialNode', '', 'start', 'r', None), ('TrikV62ClearEncoder', '', 'clear encoders', 'r', None),
         ('TrikRemoveFile', '', 'remove the old log', 'r', None), ('Function', 'P02 = 0.0', 'filter start\nvalues: P, Q, R', 'r', 1),
         ('Loop', '', 'repeat\n100 times', 't', None)] + CAL[1:] + [
    ('Function', 'last_seg = ', 'settings:\nrobot, path,\nlookahead', 'b', 3), ('PreconditionalLoop', 'last_seg', 'until the\nend of path', 't', 4),
    ('Function', 'gyroscope[2] - g_gd', 'gyro\ncourse', 'b', 5), ('Function', 'theta_l = encoder4', 'odometry', 't', 6),
    ('Function', 'ds = path - prev_path', 'Kalman\nfilter', 'b', 7), ('Subprogram', '', 'pure\npursuit', 'b', 8),
    ('Function', 'str = str .. theta_l', 'log line', 'b', 9), ('TrikV6EnginesForward', 'M3', 'right\nmotor M3', 'b', 10),
    ('TrikV6EnginesForward', 'M4', 'left\nmotor M4', 'b', 10), ('Timer', '5', 'wait 5 ms', 't', None),
    ('TrikV6EnginesStop', '', 'motors off', 'l', 11), ('TrikWriteToFile', '', 'write the log', 'l', 12), ('FinalNode', '', 'end', 'l', None)]
LAB14SUB = [('InitialNode', '', 'start', 'l', None), ('Function', 'x1 = X_ref[seg]', '8a', 'l', None), ('IfBlock', '', '8b', 'l', None),
            ('Function', 'seg = seg + 1', '8c', 'r', None), ('Function', 'kappa = 2', '8d', 'l', None), ('FinalNode', '', 'back', 'l', None)]

VIEW = [('InitialNode', '', 'start', 'r', None), ('Function', 'waitTimer = ', 'settings', 'b', 1), ('PreconditionalLoop', 'buttonUp', 'until button\n"up"', 't', 2),
        ('Function', 'moveControl = moveControl', 'forward\nor back', 'b', 3), ('TrikV6EnginesForward', 'M3', 'M3', 't', 4), ('TrikV6EnginesForward', 'M4', 'M4', 't', 4),
        ('ClearScreen', '', 'clear\nscreen', 't', 5), ('TrikReadLidar', '', 'read\nlidar', 'b', 6), ('Function', 'i = 0;', 'first\nbeam', 't', None),
        ('PreconditionalLoop', 'i < 360', '360\nbeams', 't', 7), ('Function', 'distance = data[i]', 'beam to\npixel', 't', 8), ('IfBlock', '', 'saw\nsomething?', 't', 9),
        ('TrikDrawPixel', '', 'draw it', 't', 10), ('Function', 'i = i + 1', 'next\nbeam', 'b', None), ('TrikDrawLine', '', 'line = robot\nforward', 'b', 11),
        ('Timer', '', 'wait 0.5 s', 'b', 12), ('TrikV6EnginesStop', '', 'motors off', 'r', None), ('FinalNode', '', 'end', 'r', None)]

MAP = [r for r in LAB13 if r[:2] not in (('TrikRemoveFile', 'trajectory'), ('PreconditionalLoop', 'eps_th'), ('Function', 'i = i +1'))] + [
    ('TrikRemoveFile', 'trajectory', '', 'r', None), ('TrikRemoveFile', 'map_data', 'remove the old files', 'r', None),
    ('PreconditionalLoop', 'eps_th', 'until pose\nreached', 't', 5), ('Subprogram', '', 'Scan and map', 'r', 18), ('Function', 'i = i +1', 'next pose', 'r', 15)]
MAPSUB = [('InitialNode', '', 'start', 'l', None), ('TrikV6EnginesStop', '', 'stop', 'l', 'a'), ('TrikWriteToFile', 'trajectory', 'save the drive log', 'r', 'b'),
          ('TrikReadLidar', '', 'read lidar', 'l', 'c'), ('Function', 'line = i ..', 'pose of\nthis scan', 'l', 'd'), ('PreconditionalLoop', 'j < 360', '360\nbeams', 'l', 'e'),
          ('Function', 'd = scan[j]', 'beam to a\npoint of the room', 't', 'f'), ('IfBlock', '', 'saw\nsomething?', 't', 'g'), ('TrikDrawPixel', '', 'dot on the\nscreen', 't', 'h'),
          ('Function', 'j = j + 1', 'next beam', 'b', None), ('TrikWriteToFile', 'map_data', 'write the scan', 'l', 'i'), ('TrikPrintText', '', 'text "scan i"', 'l', 'j'),
          ('Function', 'prev_time = time()', 'clock for\nthe gyro', 'l', 'k'), ('FinalNode', '', 'back', 'l', None)]
