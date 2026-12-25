def migrate_cluster_hud_fps(params):
  """Move the old Surround default once, before manager fills in missing settings."""
  if params.get_bool("ClusterHudSurroundFpsMigrated"):
    return
  if params.get_int("ClusterHudSurroundFps") == 15:
    params.put_int("ClusterHudSurroundFps", 30)
  params.put_bool("ClusterHudSurroundFpsMigrated", True)
