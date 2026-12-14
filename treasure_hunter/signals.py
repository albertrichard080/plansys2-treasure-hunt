"""Ctrl+C handling for the two processes of the package."""

import signal


def interrupt_on_signals():
    """
    Turn SIGINT and SIGTERM into KeyboardInterrupt in the main thread.

    rclpy's own handler is switched off (rclpy.init with SignalHandlerOptions.NO) so
    that the process can still publish a last zero velocity before the context goes.
    Installing the handler explicitly also covers a SIGINT inherited as ignored,
    which happens when the launch is started in the background from a script.
    """
    def interrupt(signum, frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
