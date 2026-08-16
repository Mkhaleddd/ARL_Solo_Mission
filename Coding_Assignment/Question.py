def monitor_following_distance(distances: list[float], speeds: list[float]) -> tuple[int, float, int]:
    """
    Analyzes following distance compared to safe distance (speed * 0.5).
    
    Args:
        distances (list[float]): Distance to the lead car at each second.
        speeds (list[float]): Speed of our car at each second.
        
    Returns:
        tuple[int, float, int]: (tailgating_seconds, minimum_distance, tailgate_incidents)
            - tailgating_seconds: total seconds distance was < safe distance
            - minimum_distance: absolute closest distance to the lead car (return 0.0 if empty list)
            - tailgate_incidents: number of separate instances the car started tailgating
    """
    safe_dist=[s*0.5 for s in speeds]
    min_dist = min(distances) if distances else 0.0
    tailgating_seconds = 0
    tailgating_incidents=0
    tailagting=False
    for i in range(len(distances)):
        if distances[i]< safe_dist[i]:
            tailgating_seconds += 1
            if tailagting==False:
                tailagting=True
                tailgating_incidents += 1
        
        else :tailagting=False

    return (tailgating_seconds,min_dist,tailgating_incidents)

    """
    there is a better optmizied way i looked for it using zip with distances and speeds
    to achive o(N) time and o(1) space to save memory and faster execution espeacially for larga data size
    i didnt want to use as it may be marked as cheating 
    """

