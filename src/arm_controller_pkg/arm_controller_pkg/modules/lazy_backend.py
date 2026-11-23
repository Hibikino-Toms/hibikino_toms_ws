"""Open hardware only on the owning control timer's first explicit operation."""


class LazyBackend:
    def __init__(self,factory):
        self.factory,self.instance=factory,None

    def _get(self):
        if self.instance is None:
            self.instance=self.factory()
        return self.instance

    def __getattr__(self,name):
        if name=='last_state' and self.instance is None:
            return None
        if name=='startup_readback_report' and self.instance is None:
            return []
        return getattr(self._get(),name)

    def close(self):
        if self.instance is not None:
            return self.instance.close()

    def stop(self):
        if self.instance is not None:
            return self.instance.stop()
