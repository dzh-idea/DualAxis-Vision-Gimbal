"""Worker ownership and camera startup failure; no VideoCapture device is opened."""
from threading import Event
from unittest import TestCase, mock

from vision.capture import Latest, camera


class Blocked:
    def __init__(self, fail_close=False):
        self.reading = Event()
        self.resume = Event()
        self.releases = 0
        self.fail_close = fail_close

    def read(self):
        self.reading.set()
        self.resume.wait(3.)
        return True, object()

    def release(self):
        self.releases += 1
        if self.fail_close:
            raise OSError("simulated backend release failure")


class CameraLifetime(TestCase):
    def test_close_cannot_silently_leave_a_blocked_capture(self):
        source = Blocked()
        latest = Latest(source)
        try:
            self.assertTrue(source.reading.wait(1.))
            with self.assertRaises(TimeoutError):
                latest.close()
            self.assertEqual(source.releases, 0)
        finally:
            source.resume.set()
            latest.close()
        self.assertEqual(source.releases, 1)
        latest.close()
        self.assertEqual(source.releases, 1)

    def test_no_late_frame_after_close(self):
        source = Blocked()
        latest = Latest(source)
        self.assertTrue(source.reading.wait(1.))
        latest._stop.set()
        source.resume.set()
        latest.close()
        with self.assertRaises(RuntimeError):
            latest.take()

    def test_failed_release_reaches_owner(self):
        source = Blocked(fail_close=True)
        latest = Latest(source)
        self.assertTrue(source.reading.wait(1.))
        latest._stop.set()
        source.resume.set()
        with self.assertRaisesRegex(OSError, "release"):
            latest.close()
        self.assertEqual(source.releases, 1)

    def test_configuration_error_releases_open_handle(self):
        source = mock.Mock()
        source.isOpened.return_value = True
        source.set.side_effect = RuntimeError("configuration failed")
        with mock.patch("vision.capture.cv2.VideoCapture", return_value=source):
            with self.assertRaisesRegex(RuntimeError, "configuration"):
                camera(0, 640, 480, 30)
        source.release.assert_called_once_with()

    def test_worker_startup_error_releases_open_handle(self):
        source = mock.Mock()
        source.isOpened.return_value = True
        with mock.patch("vision.capture.cv2.VideoCapture", return_value=source), \
                mock.patch("vision.capture.threading.Thread.start", side_effect=OSError("worker")):
            with self.assertRaisesRegex(OSError, "worker"):
                camera(0, 640, 480, 30)
        source.release.assert_called_once_with()
