for i in range(p.getNumJoints(robot)):
    info = p.getJointInfo(robot, i)
    print(
        i,
        info[1].decode(),      # joint name
        info[12].decode()      # child link name
    )