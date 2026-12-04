# encoding: ascii-8bit

Gem::Specification.new do |s|
  s.name = 'openc3-cosmos-usagi'
  s.summary = 'OpenC3 COSMOS plugin for the Usagi avionics'
  s.description = <<-EOF
    Telemetry definitions and USB interface for the Usagi core board.
  EOF
  s.authors = ['Usagi Avionica']
  s.platform = Gem::Platform::RUBY
  s.required_ruby_version = '>= 3.0'

  if ENV['VERSION']
    s.version = ENV['VERSION'].dup
  else
    time = Time.now.strftime("%Y%m%d%H%M%S")
    s.version = '0.0.0' + ".#{time}"
  end
  s.files = Dir.glob("{targets,lib,public,tools,microservices}/**/*") + %w(Rakefile plugin.txt)
  # Running tests or scripts locally writes bytecode next to the source; keep it out of the gem.
  s.files = s.files.reject { |file| file.include?('__pycache__') }

  s.metadata = {
    "openc3_cosmos_minimum_version" => "7.6.0",
  }
end
