"""HuNavPlugin::InitializeAgents asks the world generator for the agents once, at Gazebo
start, and waits only 200 ms for the answer (result.wait_for(200 ms), no retry). If the
answer is late, the plugin logs 'Failed to call service get_agents' and the whole run has
no humans. The generator answers that single request and then shuts down, so a retry
would not help: wait longer instead. Seen in step 3/3.1 (e.g. doorway u_turn db0.15
seed105: 'Initializing agents' at .758, 'Failed to call service get_agents' at .958,
the generator's 'Sending 1 agents' printed after it)."""
import re
from pathlib import Path

source = Path('/home/hunav_gz_ws/src/hunav_gazebo_wrapper/src/HuNavPlugin.cpp')
text = source.read_text()
pattern = re.compile(r'std::chrono::duration<int,\s*std::milli>\s+ms\(200\);')
matches = pattern.findall(text)
assert len(matches) == 1, f'expected one 200 ms get_agents timeout in HuNavPlugin.cpp, found {len(matches)}'
text = pattern.sub('std::chrono::duration<int, std::milli> ms(10000);  // was 200 ms (crowd_aware)', text)
assert 'Failed to call service get_agents' in text, 'unexpected InitializeAgents'
source.write_text(text)
print('HuNavPlugin get_agents timeout: 200 ms -> 10 s')
