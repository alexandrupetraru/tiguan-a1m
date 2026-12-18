"""Small startup gates for the A1M hardware integration."""


def startup_registered(params, unregistered_dongle_id: str) -> bool:
  """Allow the explicitly marked A1M device to enter onroad unregistered."""
  return params.get("DongleId") != unregistered_dongle_id or params.get_bool("A1mDevice")
