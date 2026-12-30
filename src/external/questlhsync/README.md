# QuestLHSync solver

The platform independent core of QuestLHSync: it aligns the lighthouse tracking space to a headset's own tracking
space, from the flashes of the base stations that the headset's cameras see.

- Original project: <https://github.com/CreoleVR/QuestLHSync> (MIT)
- These files: `src/driver/{sync.cpp,sync.h,mathx.h,json.h}` and `src/common/openhouse_room.h` of <https://github.com/YusufOzmen01/QuestLHSync>, commit
  `dab650fb56d630570f8f3661c273ce904336649a`. That fork adds what 1.0 base stations and openhouse need.

Changed here: `sync.cpp` and `sync.h` take moved and removed stations along without starting over, forget what they
learned about lamps when the headset's space is a new one, and can test a frame without changing anything.
`fresh_lamp_cache.h` was added for that. The other files are as they were.
