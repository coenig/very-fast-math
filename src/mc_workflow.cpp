//============================================================================================================
// C O P Y R I G H T
//------------------------------------------------------------------------------------------------------------
/// \copyright (C) 2025 Robert Bosch GmbH. All rights reserved.
//============================================================================================================
/// @file

#include "model_checking/mc_workflow.h"
#include "testing/interactive_testing.h"
#include "vfmacro/script.h"
#include <algorithm>
#include <thread>
#include <map>
#include <mutex>
#include <tuple>
#include <regex>

using namespace vfm;
using namespace mc;

McWorkflow::McWorkflow() : McWorkflow(nullptr, nullptr)
{}

McWorkflow::McWorkflow(const std::shared_ptr<DataPack> data, const std::shared_ptr<FormulaParser> parser) : Failable("McWorkflow")
{
   resetParserAndData(data, parser);
}

void vfm::mc::McWorkflow::resetParserAndData()
{
   resetParserAndData(nullptr, nullptr);
}

void McWorkflow::resetParserAndData(const std::shared_ptr<DataPack> data, const std::shared_ptr<FormulaParser> parser)
{
   if (data) {
      data_ = data;
   }
   else {
      data_ = std::make_shared<DataPack>();
   }

   if (parser) {
      parser_ = parser;
   } else {
      parser_ = std::make_shared<FormulaParser>();
      parser_->addDefaultDynamicTerms();
      parser_->addnuSMVOperators(TLType::LTL);
   }
}

void vfm::mc::McWorkflow::generateEnvmodels(
   const std::string& path_template, 
   const std::string& json_tpl_filename,
   const std::string& envmodel_entrance_filename,
   const std::shared_ptr<std::mutex> formula_evaluation_mutex)
{
   const auto path_generated{ getGeneratedDir(path_template, json_tpl_filename) };
   const auto path_planner{ getBPIncludesFileDir(path_template, json_tpl_filename) };
   const auto path_cached{ getCachedDir(path_template, json_tpl_filename) };
   const std::string path_json{ path_template + "/" + getJsonFileNameFromJsonTemplateFileName(json_tpl_filename) };
   const auto path_envmodel_folder{ getEnvmodelDir(path_template, json_tpl_filename) };
   const auto path_envmodel{ path_envmodel_folder / envmodel_entrance_filename };
   preprocessAndRewriteJSONTemplate(path_template, json_tpl_filename, formula_evaluation_mutex);

   const auto template_root = getTemplateJSON(path_template + "/" + json_tpl_filename);
   const auto template_values = template_root.value(JSON_TEMPLATE_DENOTER, nlohmann::json::object());
   const bool is_ucd{ template_values.contains("UCD") && template_values["UCD"] == true };
   if (is_ucd && template_values.contains("UCD_ADDONS") && !template_values["UCD_ADDONS"].is_string()) {
      addFatalError("UCD_ADDONS must be a string.");
      return;
   }
   const std::string ucd_addons{ is_ucd ? template_values.value("UCD_ADDONS", std::string{}) : std::string{} };

   auto envmodeldefs{ test::retrieveEnvModelDefinitionFromJSON(path_json, test::EnvModelCachedMode::always_regenerate) };

   std::map<test::EnvModelConfig, std::string> env_model_configs{};
   std::set<std::string> relevant_variables{};
   int max{ (int)envmodeldefs.size() };
   int cnt{ 1 };

   for (const auto& envmodeldef : envmodeldefs) { // Create empty dirs to make visualization nicer.
      if (envmodeldef.first != JSON_TEMPLATE_DENOTER) {
         StaticHelper::createDirectoriesSafe(path_generated.string() + envmodeldef.first);
      }
   }

   StaticHelper::createDirectoriesSafe(path_generated.string());

   for (const auto& envmodeldef : envmodeldefs) {
      if (!test::isMortyLiveMode()) StaticHelper::writeTextToFile(std::to_string(cnt) + "#" + std::to_string(max) + "#" + envmodeldef.first, path_generated.string() + "/progress.morty");
      addNote("Generating EnvModel " + std::to_string(cnt++) + "/" + std::to_string(max) + ".");

      if (envmodeldef.first != JSON_TEMPLATE_DENOTER) {
         test::doParsingRun(
            envmodeldef,
            ".",
            StaticHelper::toStringGenericPath(path_envmodel),
            StaticHelper::toStringGenericPath(path_planner),
            StaticHelper::toStringGenericPath(path_generated),
            StaticHelper::toStringGenericPath(path_cached),
            path_template + "/" + json_tpl_filename,
            path_envmodel_folder,
            GUI_NAME + "_Related");
         if (is_ucd) {
            const auto main_path{ std::filesystem::path(path_generated.string() + envmodeldef.first) / "main.smv" };
            auto main_smv{ StaticHelper::readFile(main_path) };
            if (!replaceUCDAddons(main_smv, ucd_addons, envmodeldef.first)) return;
            StaticHelper::writeTextToFile(main_smv, main_path);
         }
      }
   }

   if (!test::isMortyLiveMode()) StaticHelper::removeFileSafe(path_generated.string() + "/progress.morty");
}

bool vfm::mc::McWorkflow::replaceUCDAddons(std::string& main_smv, const std::string& addons, const std::string& config_name) const
{
   const std::string begin{ "--ADDONS" };
   const std::string end{ "--EO-ADDONS" };
   const auto begin_pos{ main_smv.find(begin) };
   const auto end_pos{ main_smv.find(end, begin_pos) };
   if (begin_pos == std::string::npos || end_pos == std::string::npos) {
      addFatalError("Missing add-on markers in " + config_name);
      return false;
   }
   const auto offset{ begin_pos + begin.size() };
   main_smv.replace(offset, end_pos - offset, "\n-- UCD addons --\n" + addons + "\n-- EO UCD addons --\n");
   return true;
}

std::vector<std::string> vfm::mc::McWorkflow::runMCJobs(
   const std::filesystem::path& path_generated_config_level,
   const std::function<bool(const std::string& folder)> job_selector,
   const std::string& path_template, 
   const std::string& path_json, 
   const std::string& json_tpl_filename, 
   const int num_threads,
   const bool delete_old_output)
{
   std::filesystem::file_time_type dummy_time{};

   return runMCJobs(
      path_generated_config_level,
      job_selector, 
      path_template, 
      path_json, 
      json_tpl_filename,
      dummy_time,
      nullptr, 
      num_threads, 
      delete_old_output);
}

std::vector<std::string> McWorkflow::runMCJobs(
   const std::filesystem::path& path_generated_config_level,
   const std::function<bool(const std::string& folder)> job_selector,
   const std::string& path_template,
   const std::string& path_json,
   const std::string& json_tpl_filename,
   std::filesystem::file_time_type& previous_write_time,
   const std::shared_ptr<std::mutex> formula_evaluation_mutex,
   const int num_threads,
   const bool delete_old_output)
{
   std::filesystem::path path_generated_parent = path_generated_config_level.parent_path();
   std::vector<std::string> possibles{};
   std::string prefix{ path_generated_config_level.filename().string() };

   if (test::isMortyLiveMode()) {
      const auto priorities{ StaticHelper::split(getValueForJSONKeyAsString("UCD_CONFIG_PRIOS", path_json, json_tpl_filename, JSON_TEMPLATE_DENOTER), ";") };
      for (const auto& config_name : priorities) {
         if (!config_name.empty()) possibles.push_back(path_generated_config_level.string() + config_name);
      }
   } else {
      for (const auto& entry : std::filesystem::directory_iterator(path_generated_parent)) {
         std::string possible{ entry.path().filename().string() };
         if (std::filesystem::is_directory(entry) && possible != prefix && StaticHelper::stringStartsWith(possible, prefix)) {
            possibles.push_back(entry.path().string());
         }
      }
   }

   { // Scope which makes us wait for finishing the jobs before entering the next line.
      ThreadPool pool(test::isMortyLiveMode() ? (std::max)(1, (std::min)(num_threads, static_cast<int>(possibles.size()))) : num_threads);

      for (const auto& folder : possibles) {
         if (!test::isMortyLiveMode()) {
            std::this_thread::sleep_for(std::chrono::seconds(1));
         }

         const std::string config_name{ std::filesystem::path(folder).filename().string() };

         if (job_selector(config_name)) {
            pool.enqueue([this, folder, &path_generated_parent, &prefix, &path_template, &path_json, &json_tpl_filename, &previous_write_time, formula_evaluation_mutex, delete_old_output] {
               runMCJob(folder, folder.substr(path_generated_parent.string().size() + prefix.size() + 1), path_template, path_json, json_tpl_filename, previous_write_time, formula_evaluation_mutex, delete_old_output);
            });
         }
      }
   }

   return possibles;
}

void McWorkflow::runMCJob(
   const std::filesystem::path& path_generated_config_level,
   const std::string& config_name,
   const std::string& path_template, 
   const std::string& path_json,
   const std::string& json_tpl_filename,
   const bool delete_old_output)
{
   std::filesystem::file_time_type dummy_time{};

   runMCJob(
      path_generated_config_level,
      config_name,
      path_template,
      path_json,
      json_tpl_filename,
      dummy_time,
      nullptr,
      delete_old_output );
}

void McWorkflow::runMCJob(
   const std::filesystem::path& path_generated_config_level,
   const std::string& config_name,
   const std::string& path_template,
   const std::string& path_json,
   const std::string& json_tpl_filename,
   std::filesystem::file_time_type& previous_write_time, 
   const std::shared_ptr<std::mutex> formula_evaluation_mutex,
   const bool delete_old_output
)
{
   const auto path_cached{ getCachedDir(path_json, json_tpl_filename) };
   const auto path_external{ getExternalDir(path_json, json_tpl_filename) };
   const auto cex_file_name{ getCEXFileName(path_json, json_tpl_filename) };
   bool generate_preview{ false };
   
   if (!test::isMortyLiveMode() || !std::filesystem::exists(path_generated_config_level / "script.cmd")) {
      std::lock_guard<std::mutex> lock{ main_file_mutex_ };

      addNote("Running model checker and creating preview for folder '" + path_generated_config_level.string() + "' (config: '" + config_name + "').");

      if (delete_old_output) {
         deleteMCOutputFromFolder(path_generated_config_level, true, path_json, previous_write_time);
      }

      preprocessAndRewriteJSONTemplate(path_json, json_tpl_filename, formula_evaluation_mutex);

      if (!putJSONIntoDataPack(path_json, json_tpl_filename)) return;
      if (!putJSONIntoDataPack(path_json, json_tpl_filename, config_name)) return;

      data_->addStringToDataPack(path_template, macro::MY_PATH_VARNAME); // Set the script processors home path (for the case it's not already been set during EnvModel generation).

      std::string main_smv{ StaticHelper::readFile(path_generated_config_level / "main.smv") };
      auto main_smv_orig = main_smv;
      std::string script_template{ StaticHelper::readFile(path_template + "/script.tpl") };
      std::string generated_script{ CppParser::generateScript(script_template, data_, parser_) };
      StaticHelper::writeTextToFile(generated_script, path_generated_config_level / "script.cmd");

      addNote("Created script.cmd with the following content:\n" + StaticHelper::readFile(path_generated_config_level / "script.cmd") + "<EOF>");

      static const std::string ADDONS_BEGIN{ "--ADDONS" };
      static const std::string ADDONS_END{ "--EO-ADDONS" };

      const auto spec_part{ regenerateSpecPart(main_smv, path_template, path_generated_config_level) };

      if (StaticHelper::stringContains(spec_part, "MORTY_PLACEHOLDER_SPEC")
         || StaticHelper::stringContains(main_smv_orig, "-- UCD addons --")) {
         // TODO: This is a bit of a hack. To have the correct git commit, we keep
         // everything above --ADDONS from main_smv since it got regenerated there.
         // The actual addons are then taken over from the python-generated main file.
         std::string main_smv_above_addons = StaticHelper::split(main_smv, ADDONS_BEGIN).at(0);
         std::string main_smv_orig_below_addons = StaticHelper::split(main_smv_orig, ADDONS_BEGIN).at(1);

         main_smv = main_smv_above_addons + "\n" + ADDONS_BEGIN + "\n" + main_smv_orig_below_addons;
      } else {
         generate_preview = true;
      }

      StaticHelper::writeTextToFile(main_smv, path_generated_config_level / "main.smv");
   }

   test::convenienceArtifactRunHardcoded(
      test::MCExecutionType::mc, 
      path_generated_config_level.string(), 
      "FAKE_PATH_NOT_USED", 
      path_template, 
      "FAKE_PATH_NOT_USED", 
      path_cached.string(), 
      path_external.string(),
      ".",
      cex_file_name.string());

   if (generate_preview) generatePreview(path_generated_config_level, 0);

   addNote("Model checker run finished for folder '" + path_generated_config_level.string() + "'.");
}

void McWorkflow::regenerateScriptAndSpec(
   const std::filesystem::path& path_generated_config_level,
   const std::string& config_name,
   const std::string& path_template,
   const std::string& path_json,
   const std::string& json_tpl_filename)
{
   if (!putJSONIntoDataPack(path_json, json_tpl_filename)) return;
   if (!putJSONIntoDataPack(path_json, json_tpl_filename, config_name)) return;

   addNote("Regenerating script.cmd and SPEC part of main.smv in '" + path_generated_config_level.string() + "' (config: '" + config_name + "').");
   data_->addStringToDataPack(path_template, macro::MY_PATH_VARNAME);
   const std::string script_template{ StaticHelper::readFile(path_template + "/script.tpl") };
   StaticHelper::writeTextToFile(CppParser::generateScript(script_template, data_, parser_), path_generated_config_level / "script.cmd");

   std::string main_smv{ StaticHelper::readFile(path_generated_config_level / "main.smv") };
   regenerateSpecPart(main_smv, path_template, path_generated_config_level);
   StaticHelper::writeTextToFile(main_smv, path_generated_config_level / "main.smv");
}

std::string McWorkflow::regenerateSpecPart(
   std::string& main_smv,
   const std::string& path_template,
   const std::filesystem::path& path_generated_config_level)
{
   static const std::string SPEC_BEGIN{ "--SPEC-STUFF" };
   static const std::string SPEC_END{ "--EO-SPEC-STUFF" };

   auto spec_part = StaticHelper::removePartsOutsideOf(StaticHelper::readFile(path_template + "/main.tpl"), SPEC_BEGIN, SPEC_END);
   data_->addStringToDataPack(path_generated_config_level.string(), "FULL_GEN_PATH"); // TODO: Add this already during EnvModel generation.
   spec_part = vfm::macro::Script::processScript(spec_part, macro::Script::DataPreparation::both, false, data_, parser_);

   main_smv = StaticHelper::removeMultiLineComments(main_smv, SPEC_BEGIN, SPEC_END)
      + SPEC_BEGIN + "\n" + spec_part + "\n" + SPEC_END + "\n";

   return spec_part;
}

void McWorkflow::createTestCase(
   const std::string& generated_parent_dir, 
   const std::string& id, 
   const std::map<std::string, std::string>& modes)
{
   Failable::getSingleton()->addNote("Running test case generation for '" + id + "'.");

   mc::trajectory_generator::VisualizationLaunchers::quickGenerateGIFs(
      { 0, 1, 2, 3, 4, 5, 6, 7, 8, 9 },
      generated_parent_dir + "/" + id,
      "debug_trace_array",
      "", // Use default scaling file location.
      mc::trajectory_generator::CexType(mc::trajectory_generator::CexTypeEnum::smv),
      modes);

   Failable::getSingleton()->addNote("Finished test case generation for '" + id + "'.");
}

void vfm::mc::McWorkflow::createTestCases(
   const std::map<std::string, std::string>& modes,
   const std::string& path_template,
   const std::string& path_json,
   const std::string& json_tpl_filename,
   const std::vector<std::string>& sec_ids)
{
   // COP fix:
   const std::string json_tpl_filename_only{ std::filesystem::path(json_tpl_filename).filename().string() };
   std::vector<std::thread> threads{};
   int numThreads{ 0 };

   for (const auto& sec_id : sec_ids) {
      bool spawned{ false };

      while (!spawned) {
         if (numThreads < test::MAX_THREADS) {
            threads.emplace_back(std::thread(
               createTestCase,
               getGeneratedParentDir(path_json, json_tpl_filename_only).string(), // COP fix.
               sec_id,
               //sec.slider_->value(),
               modes));

            spawned = true;
            numThreads++;
         }
         else if (!threads.empty()) {
            threads.front().join();
            threads.erase(threads.begin());
            numThreads--;
         }
      }
   }

   for (auto& t : threads) t.join();
}

void McWorkflow::generatePreview(const std::filesystem::path& path_generated_config_level, const int cex_num)
{
   addNote("Generating preview for folder '" + path_generated_config_level.string() + "'.");

   trajectory_generator::VisualizationLaunchers::quickGenerateGIFs(
      { cex_num },
      path_generated_config_level.string(),
      "debug_trace_array",
      "", // Use default scaling file location.
      trajectory_generator::CexType(trajectory_generator::CexTypeEnum::smv),
      std::map<std::string, std::string>{ mc::TESTCASE_MODE_PREVIEW, mc::TESTCASE_MODE_PREVIEW_2 });

   //refreshPreview(); // TODO: Function not taken over. Do we need it here?
}

void McWorkflow::deleteMCOutputFromFolder(
   const std::filesystem::path& path_generated,
   const bool actually_delete_gif,
   const std::string& path_template,
   std::filesystem::file_time_type& previous_write_time
)
{
   //StaticHelper::removeFileSafe(path_generated + "/" + "main.smv"); // Do NOT remove main.smv. It only gets changed at this point.

   auto path_result{ path_generated / "debug_trace_array.txt" };
   auto path_runtimes{ path_generated / "mc_runtimes.txt" };
   auto path_script{ path_generated / "script.cmd" };

   auto path_prose_description{ path_generated / PROSE_DESC_NAME };
   auto path_planner_smv{ path_generated / "planner.cpp_combined.k2.smv" };
   auto path_generated_preview{ path_generated / "preview" };

   if (actually_delete_gif) {
      for (int i = 0; i < 100; i++) StaticHelper::removeAllFilesSafe(path_generated / std::to_string(i));
      addNote("Deleting folder '" + path_generated_preview.string() + "'.");
      StaticHelper::removeAllFilesSafe(path_generated_preview);
   }
   else {
      addNote("Overwriting folder '" + path_generated_preview.string() + "'.");
      copyWaitingForPreviewGIF(path_generated, path_template, previous_write_time);
   }

   if (std::filesystem::exists(path_prose_description)) {
      addNote("Deleting file '" + path_prose_description.string() + "'.");
      StaticHelper::removeFileSafe(path_prose_description);
   }

   if (std::filesystem::exists(path_planner_smv)) {
      addNote("Deleting file '" + path_planner_smv.string() + "'.");
      StaticHelper::removeFileSafe(path_planner_smv);
   }

   if (std::filesystem::exists(path_result)) {
      addNote("Deleting file '" + path_result.string() + "'.");
      StaticHelper::removeFileSafe(path_result);
   }

   if (std::filesystem::exists(path_runtimes)) {
      addNote("Deleting file '" + path_runtimes.string() + "'.");
      StaticHelper::removeFileSafe(path_runtimes);
   }

   if (std::filesystem::exists(path_script)) {
      addNote("Deleting file '" + path_script.string() + "'.");
      StaticHelper::removeFileSafe(path_script);
   }
}

nlohmann::json McWorkflow::getJSON(const std::string& path) const
{
   // Live mode looks up config values several times per query; reparse only when the file changed.
   static std::mutex cache_mutex{};
   static std::map<std::string, std::tuple<std::filesystem::file_time_type, std::uintmax_t, nlohmann::json>> cache{};
   std::error_code ec{};
   const auto write_time{ std::filesystem::last_write_time(path, ec) };
   const auto size{ ec ? 0 : std::filesystem::file_size(path, ec) };
   const bool cachable{ test::isMortyLiveMode() && !ec };

   if (cachable) {
      std::lock_guard<std::mutex> lock{ cache_mutex };
      const auto cached{ cache.find(path) };
      if (cached != cache.end() && std::get<0>(cached->second) == write_time && std::get<1>(cached->second) == size) {
         return std::get<2>(cached->second);
      }
   }

   std::string json_text{ StaticHelper::readFile(path) };
   nlohmann::json json{};

   try {
      json = nlohmann::json::parse(json_text);
   }
   catch (const nlohmann::json::parse_error& e) {
      addError("Json file not loaded from '" + path + "'.");
      return json;
   }

   if (cachable) {
      std::lock_guard<std::mutex> lock{ cache_mutex };
      cache[path] = { write_time, size, json };
   }

   return json;
}

static const std::string DUMMY_RANGE_VAR_NAME{ "DUMMYVAR" };

nlohmann::json McWorkflow::getTemplateJSON(const std::string& path) const
{
   auto config = getJSON(path);
   const std::string final_template_name{ "!" + JSON_TEMPLATE_DENOTER };
   const bool central_final{ config.contains(final_template_name) };
   if (central_final && config.contains(JSON_TEMPLATE_DENOTER)) {
      addFatalError("Duplicate #TEMPLATE objects in '" + path + "'.");
      return {};
   }
   const std::string template_name{ central_final ? final_template_name : JSON_TEMPLATE_DENOTER };
   if (!config.contains(template_name) || !config[template_name].is_object()) return config;
   const bool is_ucd = (config[template_name].contains("UCD") && config[template_name]["UCD"] == true)
      || (config[template_name].contains("!UCD") && config[template_name]["!UCD"] == true);
   if (central_final && !is_ucd) {
      addFatalError("Final #TEMPLATE requires UCD in '" + path + "'.");
      return {};
   }
   if (central_final) {
      config[JSON_TEMPLATE_DENOTER] = config[final_template_name];
      config.erase(final_template_name);
   }
   auto& central = config[JSON_TEMPLATE_DENOTER];
   std::set<std::string> final_fields;
   const auto normalize_parameters = [this](const nlohmann::json& parameters, const std::string& source,
                                            std::set<std::string>& finals) {
      auto normalized = nlohmann::json::object();
      for (const auto& [key, value] : parameters.items()) {
         const bool final = !key.empty() && key.front() == '!';
         const auto name = final ? key.substr(1) : key;
         if (name.empty() || name.front() == '!') {
            addFatalError("Invalid final parameter '" + key + "' in '" + source + "'.");
            return nlohmann::json{};
         }
         if (normalized.contains(name)) {
            addFatalError("Duplicate parameter '" + name + "' after removing final markers in '" + source + "'.");
            return nlohmann::json{};
         }
         normalized[name] = value;
         if (final) finals.insert(name);
      }
      return normalized;
   };
   if (is_ucd) central = normalize_parameters(central, path, final_fields);
   if (central.contains("UCD_EXP_NUM") && (!central["UCD_EXP_NUM"].is_number_integer()
      || central["UCD_EXP_NUM"].get<int>() < 0)) {
      addFatalError("UCD_EXP_NUM must be a nonnegative integer in '" + path + "'.");
      return {};
   }
   if (central.contains("UCD_TASK") && central["UCD_TASK"] == "") return config;
   const auto load_task_values = [&](const std::filesystem::path& task_path, std::set<std::string>& task_finals,
                                     std::string& parent, bool& final_template) -> nlohmann::json {
      if (!std::filesystem::is_regular_file(task_path)) {
         addFatalError("Task config not found: '" + task_path.string() + "'.");
         return {};
      }
      const auto overrides = getJSON(task_path.string());
      final_template = overrides.contains(final_template_name);
      if (final_template && overrides.contains(JSON_TEMPLATE_DENOTER)) {
         addFatalError("Duplicate #TEMPLATE objects in '" + task_path.string() + "'.");
         return {};
      }
      const auto task_template_name = final_template && is_ucd ? final_template_name : JSON_TEMPLATE_DENOTER;
      if (!overrides.contains(task_template_name) || !overrides[task_template_name].is_object()) {
         addFatalError("Task config must contain a #TEMPLATE object: '" + task_path.string() + "'.");
         return {};
      }
      static const std::regex filename{ R"([^/\\]+\.tpl\.json)" };
      if (overrides.contains("EXTENDS")) {
         if (!overrides["EXTENDS"].is_string()) {
            addFatalError("Invalid EXTENDS in '" + task_path.string() + "'.");
            return {};
         }
         parent = overrides["EXTENDS"].get<std::string>();
         if (!parent.empty() && !std::regex_match(parent, filename)) {
            addFatalError("Invalid EXTENDS in '" + task_path.string() + "'.");
            return {};
         }
      }
      auto values = overrides[task_template_name];
      if (is_ucd) values = normalize_parameters(values, task_path.string(), task_finals);
      return values;
   };
   const auto task_dir = std::filesystem::path(path).parent_path() / "master_templates";
   if (is_ucd && std::filesystem::is_directory(task_dir)) {
      static const std::regex task_name{ R"([^/\\]+\.tpl\.json)" };
      std::vector<std::filesystem::path> task_paths;
      for (const auto& candidate : std::filesystem::directory_iterator(task_dir)) {
         if (candidate.is_regular_file() && std::regex_match(candidate.path().filename().string(), task_name)) {
            task_paths.push_back(candidate.path());
         }
      }
      std::sort(task_paths.begin(), task_paths.end());
      std::map<std::string, bool> final_templates;
      std::vector<std::pair<std::filesystem::path, std::string>> parents;
      std::map<std::string, std::tuple<nlohmann::json, std::set<std::string>, std::string>> task_layers;
      for (const auto& task_path : task_paths) {
         std::set<std::string> task_finals;
         std::string parent;
         bool final_template{ false };
         const auto values = load_task_values(task_path, task_finals, parent, final_template);
         if (values.is_null()) return {};
         if (central_final) {
            addFatalError("Task config '" + task_path.string() + "' cannot extend final template '" + path + "'.");
            return {};
         }
         final_templates[task_path.filename().string()] = final_template;
         parents.emplace_back(task_path, parent);
         task_layers.emplace(task_path.filename().string(), std::make_tuple(values, task_finals, parent));
         for (const auto& name : final_fields) {
            if (values.contains(name)) {
               addFatalError("Task config '" + task_path.string() + "' cannot override final parameter '"
                  + name + "' declared in '" + path + "'.");
               return {};
            }
         }
      }
      for (const auto& [child, parent] : parents) {
         if (!parent.empty() && final_templates.count(parent) && final_templates.at(parent)) {
            addFatalError("Task config '" + child.string() + "' cannot extend final template '" + (task_dir / parent).string() + "'.");
            return {};
         }
         const auto& values = std::get<0>(task_layers.at(child.filename().string()));
         std::set<std::string> visited{ child.filename().string() };
         auto ancestor = parent;
         while (task_layers.count(ancestor) && visited.insert(ancestor).second) {
            const auto& [ancestor_values, ancestor_finals, ancestor_parent] = task_layers.at(ancestor);
            for (const auto& name : ancestor_finals) {
               if (values.contains(name)) {
                  addFatalError("Task config '" + child.string() + "' cannot override final parameter '" + name
                     + "' declared in '" + (task_dir / ancestor).string() + "'.");
                  return {};
               }
            }
            ancestor = ancestor_parent;
         }
      }
   }
   const bool explicit_task = central.contains("UCD_TASK");
   if (!explicit_task && !central.contains("UCD_EXP_NUM")) return config;
   const auto task = central.value("UCD_EXP_NUM", -1);
   std::filesystem::path task_path;
   if (explicit_task) {
      static const std::regex filename{ R"([^/\\]+\.tpl\.json)" };
      if (!central["UCD_TASK"].is_string()
         || !std::regex_match(central["UCD_TASK"].get<std::string>(), filename)) {
         addFatalError("UCD_TASK must be a task filename in '" + path + "'.");
         return {};
      }
      task_path = task_dir / central["UCD_TASK"].get<std::string>();
   } else {
      task_path = task_dir / ("task_" + std::to_string(task) + ".tpl.json");
   }
   if (!explicit_task && !std::filesystem::exists(task_path)) {
      if (!std::filesystem::exists(task_dir)) return config;
      static const std::regex range_name{ R"(task_([0-9]+)-([0-9]+)\.tpl\.json)" };
      std::vector<std::filesystem::path> matches;
      for (const auto& candidate : std::filesystem::directory_iterator(task_dir)) {
         std::smatch bounds;
         const auto name = candidate.path().filename().string();
         if (!candidate.is_regular_file() || !std::regex_match(name, bounds, range_name)) continue;
         long long first, last;
         try {
            first = std::stoll(bounds[1].str());
            last = std::stoll(bounds[2].str());
         } catch (const std::out_of_range&) {
            addFatalError("Task config range is too large: '" + candidate.path().string() + "'.");
            return {};
         }
         if (first > last) {
            addFatalError("Task config range is reversed: '" + candidate.path().string() + "'.");
            return {};
         }
         if (first <= task && task <= last) matches.push_back(candidate.path());
      }
      if (matches.size() > 1) {
         addFatalError("Overlapping task config ranges for task " + std::to_string(task) + ".");
         return {};
      }
      if (matches.empty()) return config;
      task_path = matches.front();
   }
   using TaskLayer = std::tuple<std::filesystem::path, nlohmann::json, std::set<std::string>>;
   std::vector<TaskLayer> chain;
   std::set<std::filesystem::path> visited;
   while (!task_path.empty()) {
      if (!visited.insert(task_path).second) {
         addFatalError("Task config inheritance cycle at '" + task_path.string() + "'.");
         return {};
      }
      std::set<std::string> task_finals;
      std::string parent;
      bool final_template{ false };
      auto values = load_task_values(task_path, task_finals, parent, final_template);
      if (values.is_null()) return {};
      chain.emplace_back(task_path, values, task_finals);
      task_path = parent.empty() ? std::filesystem::path{} : task_dir / parent;
   }
   for (auto layer = chain.rbegin(); layer != chain.rend(); ++layer) {
      const auto& [source, values, task_finals] = *layer;
      for (const auto& name : final_fields) {
         if (values.contains(name)) {
            addFatalError("Task config '" + source.string() + "' cannot override final parameter '" + name + "'.");
            return {};
         }
      }
      if (values.contains("UCD_TASK")) {
         addFatalError("Task config cannot change UCD_TASK: '" + source.string() + "'.");
         return {};
      }
      if (!explicit_task && values.contains("UCD_EXP_NUM")
         && (!values["UCD_EXP_NUM"].is_number_integer() || values["UCD_EXP_NUM"] != task)) {
         addFatalError("Task config cannot change UCD_EXP_NUM: '" + source.string() + "'.");
         return {};
      }
      central.update(values);
      final_fields.insert(task_finals.begin(), task_finals.end());
   }
   if (central.contains("UCD_EXP_NUM") && (!central["UCD_EXP_NUM"].is_number_integer()
      || central["UCD_EXP_NUM"].get<int>() < 0)) {
      addFatalError("UCD_EXP_NUM must be a nonnegative integer in '" + path + "'.");
      return {};
   }
   return config;
}

void McWorkflow::preprocessAndRewriteJSONTemplate(
   const std::string& path_template, 
   const std::string& json_tpl_filename,
   const std::shared_ptr<std::mutex> formula_evaluation_mutex)
{
   const std::string path_json_template{ path_template + "/" + json_tpl_filename };
   const std::string path_json_plain{ path_template + "/" + getJsonFileNameFromJsonTemplateFileName(json_tpl_filename) };

   std::string s{};

   nlohmann::json j_template = getTemplateJSON(path_json_template);
   nlohmann::json j_out = {};
   const bool is_ltl{ isLTL(JSON_TEMPLATE_DENOTER, path_template, json_tpl_filename) };

   if (j_template.empty() || j_template.items().begin().key() != JSON_TEMPLATE_DENOTER) {
      addError("JSON parsing failed.");
   }

   evaluateFormulasInJSON(j_template, formula_evaluation_mutex);
   //addNote("This is the vfm heap after all the operations:\n" + data_->toStringHeap());

   addNote("Processing nuxmv formulas in JSON template: looking for variables and ranges.");
   std::set<std::string> variables{};

   for (auto& [key_config, value_config] : j_template.items()) {
      if (key_config == JSON_TEMPLATE_DENOTER) {
         for (auto& [key, value] : value_config.items()) {
            if (value.type() == nlohmann::detail::value_t::string) {
               std::string val_str{ StaticHelper::replaceAll(nlohmann::to_string(value), "\"", "") };

               if (StaticHelper::stringContains(val_str, JSON_NUXMV_FORMULA_BEGIN)) {
                  int begin{ StaticHelper::indexOfFirstInnermostBeginBracket(val_str, JSON_NUXMV_FORMULA_BEGIN, JSON_NUXMV_FORMULA_END) };
                  int end{ StaticHelper::findMatchingEndTagLevelwise(val_str, begin, JSON_NUXMV_FORMULA_BEGIN, JSON_NUXMV_FORMULA_END) };
                  std::string formula_str{ val_str };

                  StaticHelper::distributeGetOnlyInner(formula_str, begin + JSON_NUXMV_FORMULA_BEGIN.size(), end);

                  if (!StaticHelper::stringContains(formula_str, macro::INSCR_BEG_TAG)) { // Ignore script SPECs.
                      auto formula{ MathStruct::parseMathStruct(formula_str, parser_, data_, DotTreatment::as_operator) };

                      formula->applyToMeAndMyChildrenIterative([&variables, this](const MathStructPtr m)
                          {
                              auto m_var{ m->toVariableIfApplicable() };
                              if (m_var) {
                                  auto m_var_name{ m_var->getVariableName() };
                                  if (data_->isDeclared(m_var_name)) {
                                      addNote("Found variable in nuXmv formula: " + m->serializeWithinSurroundingFormula());
                                      variables.insert(m_var_name);
                                  }
                              }
                          }, TraverseCompoundsType::avoid_compound_structures);
                  }
               }
            }
         }
      }
   }

   if (variables.empty()) { // Mock some range to get exactly one config.
      variables.insert(DUMMY_RANGE_VAR_NAME);
      int address{ data_->reserveHeap(2) };
      data_->addOrSetSingleVal(DUMMY_RANGE_VAR_NAME, address);
      data_->setHeapLocation(address, 0);
      data_->setHeapLocation(address + 1, std::numeric_limits<float>::quiet_NaN());
   }

   std::vector<std::pair<std::string, std::vector<float>>> ranges{}; // Could have only single value, then it's not a real range.
   addNote("Recovering ranges from vfm heap.");
   for (const auto& var : variables) {
      addNote("Range for '" + var + "' is: ", true, "");
      ranges.push_back({ var, {} });
      int address{ (int)data_->getSingleVal(var) };

      while (!std::isnan(data_->getHeapLocation(address))) {
         ranges.back().second.push_back(data_->getHeapLocation(address));
         address++;
         addNotePlain(std::to_string(ranges.back().second.back()), " ");
      }

      addNotePlain("");
   }

   std::vector<int> arity_vec{};
   std::vector<int> counter_vec{};
   for (const auto& range : ranges) {
      arity_vec.push_back(range.second.size());
      counter_vec.push_back(range.second.size() - 1);
   }
   counter_vec.front()++;

   while (!VECTOR_COUNTER_IS_ALL_ZERO(counter_vec)) {
      VECTOR_COUNTER_DECREMENT(arity_vec, counter_vec);
      //addNote("Working on ", true, "");
      //for (int i = 0; i < counter_vec.size(); i++) {
      //   addNotePlain(std::to_string(ranges[i].second[counter_vec[i]]), " ");
      //}
      //addNotePlain("");

      nlohmann::json json_instance = instanceFromTemplate(j_template, ranges, counter_vec, is_ltl);

      j_out[json_instance.items().begin().key()] = json_instance.items().begin().value();
   }

   //std::cout << j_out.dump(3) << std::endl;

   std::ofstream json_file{};
   json_file.open(path_json_plain);
   json_file << j_out.dump(3);
   json_file.close();
}


void McWorkflow::evaluateFormulasInJSON(const nlohmann::json j_template, const std::shared_ptr<std::mutex> formula_evaluation_mutex)
{
   auto lock = (formula_evaluation_mutex == nullptr) ?
      std::unique_lock<std::mutex>()
      : std::unique_lock<std::mutex>(*formula_evaluation_mutex);

   parser_ = std::make_shared<FormulaParser>();
   parser_->addDefaultDynamicTerms();

   for (auto& [key_config, value_config] : j_template.items()) {
      if (key_config == JSON_TEMPLATE_DENOTER) {
         for (auto& [key, value] : value_config.items()) {
            if (StaticHelper::stringStartsWith(key, JSON_VFM_FORMULA_PREFIX)) {
               std::string val_str{ StaticHelper::replaceAll(nlohmann::to_string(value), "\"", "") };
               parser_->resetErrors(ErrorLevelEnum::error);
               TermPtr formula{ _val0() };

               try {
                  formula = MathStruct::parseMathStruct(val_str, parser_, data_, DotTreatment::as_operator)->toTermIfApplicable();
               }
               catch (const std::exception& e) {
                  parser_->addError("Parsing of formula '" + val_str + "' raised an unhandled error.");
               }

               if (parser_->hasErrorOccurred()) {
                  if (StaticHelper::stringContains(val_str, "@f")) {
                     int fct_name_begin_index{ StaticHelper::indexOfFirstInnermostBeginBracket(val_str, "(", ")") };
                     int fct_name_end_index{ StaticHelper::findMatchingEndTagLevelwise(val_str, fct_name_begin_index, "(", ")") };
                     int fct_pars_begin_index{ StaticHelper::indexOfFirstInnermostBeginBracket(val_str, "{", "}") };
                     int fct_pars_end_index{ StaticHelper::findMatchingEndTagLevelwise(val_str, fct_pars_begin_index, "{", "}") };
                     std::string fct_name{ val_str.substr(fct_name_begin_index + 1, fct_name_end_index - fct_name_begin_index - 1) };
                     std::string fct_pars{ val_str.substr(fct_pars_begin_index + 1, fct_pars_end_index - fct_pars_begin_index - 1) };

                     StaticHelper::trim(fct_pars);
                     int arg_num{ fct_pars.empty() ? 0 : (int)(fct_pars.size() - StaticHelper::replaceAll(fct_pars, ",", "").size() + 1) };

                     parser_->addDynamicTerm(_var("#ERROR"), fct_name, false, arg_num);
                  }
               }

               float result{ formula->eval(data_, parser_) };
            }
         }
      }
   }
}

bool McWorkflow::putJSONIntoDataPack(const std::string& path_template, const std::string& filename_json_template, const std::string& config_name)
{
   bool from_template{ config_name == JSON_TEMPLATE_DENOTER };
   bool config_valid{ false };

   try {
      const auto path = path_template + "/" + (from_template ? filename_json_template : getJsonFileNameFromJsonTemplateFileName(filename_json_template));
      nlohmann::json j = from_template ? getTemplateJSON(path) : getJSON(path);

      for (auto& [key_config, value_config] : j.items()) {
         if (key_config == config_name) {
            config_valid = true;

            for (auto& [key, value] : value_config.items()) {
               if (value.is_string()) {
                  std::string val_str = StaticHelper::replaceAll(nlohmann::to_string(value), "\"", "");
                  data_->addStringToDataPack(val_str, key);
               }
               else {
                  data_->addOrSetSingleVal(key, value);
               }
            }
         }
      }
   }
   catch (const nlohmann::json::parse_error& e) {
      //addError("#JSON Error in 'getValueForJSONKeyAsString' (key: '" + key_to_find + "', config: '" + config_name + "', from_template: " + std::to_string(from_template) + ").");
   }
   catch (...) {
      //addError("#JSON Error in 'getValueForJSONKeyAsString' (key: '" + key_to_find + "', config: '" + config_name + "', from_template: " + std::to_string(from_template) + ").");
   }

   if (!config_valid) addError("Config '" + config_name + "' not found in JSON. (Did you rename the folders by hand? You're not supposed to do that.)");

   return config_valid;
}


nlohmann::json McWorkflow::instanceFromTemplate(
   const nlohmann::json& j_template,
   const std::vector<std::pair<std::string, std::vector<float>>>& ranges,
   const std::vector<int>& counter_vec,
   const bool is_ltl)
{
   std::string name{ "_config" };

   for (int i = 0; i < counter_vec.size(); i++) {
      if (ranges[i].second.size() > 1 || ranges[i].first == DUMMY_RANGE_VAR_NAME) { // Otherwise it's not a real range, so don't spoil the folder name.
         name += "_" + ranges[i].first + "=" + StaticHelper::floatToStringNoTrailingZeros(ranges[i].second[counter_vec[i]]);
      }
   }

   nlohmann::json res = { { name.c_str(), {} } };

   for (auto& [key_config, value_config] : j_template.items()) {
      if (key_config == JSON_TEMPLATE_DENOTER) {
         for (auto& [key, value] : value_config.items()) {
            if (!StaticHelper::stringStartsWith(key, JSON_VFM_FORMULA_PREFIX)) {
               if (value.type() == nlohmann::detail::value_t::string) {
                  std::string val_str{ StaticHelper::replaceAll(nlohmann::to_string(value), "\"", "") };

                  if (StaticHelper::stringContains(val_str, JSON_NUXMV_FORMULA_BEGIN)) {
                     int begin{ StaticHelper::indexOfFirstInnermostBeginBracket(val_str, JSON_NUXMV_FORMULA_BEGIN, JSON_NUXMV_FORMULA_END) };
                     int end{ StaticHelper::findMatchingEndTagLevelwise(val_str, begin, JSON_NUXMV_FORMULA_BEGIN, JSON_NUXMV_FORMULA_END) };
                     std::string formula_str{ val_str };
                     std::string before{};
                     std::string after{};

                     StaticHelper::distributeIntoBeforeInnerAfter(before, formula_str, after, begin + JSON_NUXMV_FORMULA_BEGIN.size(), end);
                     const std::string before_without_bracket{ before.substr(0, before.size() - JSON_NUXMV_FORMULA_BEGIN.size()) };
                     std::string new_inner{};
                     const std::string after_without_bracket{ after.substr(JSON_NUXMV_FORMULA_END.size()) };

                     if (StaticHelper::stringContains(formula_str, macro::INSCR_BEG_TAG)) {
                         new_inner = formula_str; // Script-based formula.
                     }
                     else {
                         auto formula{ _id(MathStruct::parseMathStruct(formula_str, parser_, data_, DotTreatment::as_operator)->toTermIfApplicable()) };

                         formula->applyToMeAndMyChildrenIterative([&ranges, &counter_vec, this](const MathStructPtr m)
                             {
                                 auto m_var{ m->toVariableIfApplicable() };
                                 if (m_var) {
                                     auto m_var_name{ m_var->getVariableName() };

                                     for (int i = 0; i < ranges.size(); i++) {
                                         if (ranges[i].first == m_var_name) {
                                             m_var->replaceJumpOverCompounds(_val(ranges[i].second[counter_vec[i]]));
                                         }
                                     }
                                 }
                             }, TraverseCompoundsType::avoid_compound_structures);

                         new_inner = formula->child0()->isTermVal()
                             ? formula->child0()->serializePlainOldVFMStyle(MathStruct::SerializationSpecial::enforce_square_array_brackets)    // If it's only a number, use regular serialization since the nusmv one casts to int.
                             : formula->child0()->serializeNuSMV(data_, parser_); // For larger formulas, print in nusmv style since it goes directly to the model checker.
                     }

                     val_str =
                        before_without_bracket
                        + new_inner
                        + after_without_bracket;

                     if (StaticHelper::stringStartsWith(key, "SPEC")) {
                        val_str = std::string(is_ltl ? "LTLSPEC " : "INVARSPEC ") + val_str + ";";
                     }
                  }

                  // Special treatment: check if format is "-(NUM)" for some float NUM and replace with "-NUM".
                  // TODO: Should vfm serialize negative numbers - or all negative terms - to "-NUM" right away?
                  std::string val_str_tmp{ StaticHelper::removeWhiteSpace(val_str) };
                  if (StaticHelper::stringStartsWith(val_str_tmp, "-(") && StaticHelper::stringEndsWith(val_str_tmp, ")")) {
                     std::string middle_part = val_str_tmp.substr(2);
                     middle_part = middle_part.substr(0, middle_part.size() - 1);
                     if (StaticHelper::isParsableAsFloat(middle_part)) {
                        val_str = "-" + middle_part;
                     }
                  }

                  if (StaticHelper::isParsableAsFloat(val_str)) {
                     float num{ std::stof(val_str) };
                     if (StaticHelper::isFloatInteger(num)) {
                        res.begin().value()[key] = (int)num;
                     }
                     else {
                        res.begin().value()[key] = num;
                     }
                  }
                  else {
                     res.begin().value()[key] = val_str;
                  }
               }
               else {
                  res.begin().value()[key] = value;
               }
            }
         }
      }
   }

   return res;
}


void McWorkflow::copyWaitingForPreviewGIF(
   const std::filesystem::path& path_generated,
   const std::filesystem::path& path_template,
   std::filesystem::file_time_type& previous_write_time
) {
   auto path_preview_template{ path_template / "preview.img" };
   auto path_preview_target{ path_generated / "preview/preview.gif" };
   StaticHelper::createDirectoriesSafe(path_generated / "preview", false);

   if (StaticHelper::existsFileSafe(path_preview_target, false)) {
      StaticHelper::removeFileSafe(path_preview_target, false);
   }

   try {
      std::filesystem::copy(path_preview_template, path_preview_target);
   }
   catch (const std::exception& e) {
      addWarning("Directory '" + StaticHelper::absPath(path_preview_template) + "' not copied to '" + StaticHelper::absPath(path_preview_target) + "'. Error: " + e.what());
   }

   previous_write_time = StaticHelper::lastWritetimeOfFileSafe(path_preview_target, false);
}

std::string McWorkflow::getValueForJSONKeyAsString(
   const std::string& key_to_find,
   const std::string& path_template,
   const std::string& filename_json_template,
   const std::string& config_name) const
{
   std::string json_file_name{ config_name == JSON_TEMPLATE_DENOTER ? filename_json_template : getJsonFileNameFromJsonTemplateFileName(filename_json_template) };
   const auto path = path_template + "/" + json_file_name;
   nlohmann::json json = config_name == JSON_TEMPLATE_DENOTER ? getTemplateJSON(path) : getJSON(path);
   return getValueForJSONKeyAsStringPlain(key_to_find, json, config_name);
}

std::string McWorkflow::getValueForJSONKeyAsStringPlain(const std::string& key_to_find, const nlohmann::json& json, const std::string& config_name) const
{
   for (auto& [key_config, value_config] : json.items()) {
      if (key_config == config_name) {
         for (auto& [key, value] : value_config.items()) {
            if (key == key_to_find) {
               return StaticHelper::replaceAll(nlohmann::to_string(value), "\"", "");
            }
         }
      }
   }


   addFatalError("#KEY-NOT-FOUND in 'getValueForJSONKeyAsString' (key: '" + key_to_find + "', config: '" + config_name + "').");
   return "#KEY-NOT-FOUND";
}

bool McWorkflow::isLTL(
   const std::string& config, 
   const std::string& path_template,
   const std::string& filename_json_template)
{
   auto val = getValueForJSONKeyAsString("LTL_MODE", path_template, filename_json_template, config);
   return StaticHelper::isBooleanTrue(val);
}

std::filesystem::path McWorkflow::getCEXFileName(const std::string& path_template, const std::string& filename_json_template) const
{
   return getValueForJSONKeyAsString("_CEX_FILE_NAME", path_template, filename_json_template, JSON_TEMPLATE_DENOTER);
}

std::filesystem::path McWorkflow::getCachedDir(const std::string& path_template, const std::string& filename_json_template) const
{
   return getValueForJSONKeyAsString("_CACHED_PATH", path_template, filename_json_template, JSON_TEMPLATE_DENOTER);
}

std::filesystem::path McWorkflow::getBPIncludesFileDir(const std::string& path_template, const std::string& filename_json_template) const
{
   return getValueForJSONKeyAsString("_BP_INCLUDES_FILE_PATH", path_template, filename_json_template, JSON_TEMPLATE_DENOTER);
}

std::filesystem::path McWorkflow::getGeneratedDir(const std::string& path_template, const std::string& filename_json_template) const
{
   const std::string generated_dir{ getValueForJSONKeyAsString("_GENERATED_PATH", path_template, filename_json_template, JSON_TEMPLATE_DENOTER) };

   // The generated directory is concatenated literally with the config name (e.g. "_config_X") by
   // callers such as generateEnvmodels and retrievePaths. A trailing slash would create an unwanted
   // nested folder ("generated/_config_X") for the envmodel while the MC job operates on the flat
   // sibling ("generated_config_X"), silently splitting the artifacts across two folders.
   if (!generated_dir.empty() && (generated_dir.back() == '/' || generated_dir.back() == '\\')) {
      addFatalError("'_GENERATED_PATH' ('" + generated_dir + "') must not end with a trailing slash, "
         "otherwise envmodel generation and model checking would use different (nested vs. flat) "
         "output folders. Please remove the trailing slash.");
   }

   return generated_dir;
}

std::filesystem::path vfm::mc::McWorkflow::getExternalDir(const std::string& path_template, const std::string& filename_json_template) const
{
   return getValueForJSONKeyAsString("_EXTERNAL_PATH", path_template, filename_json_template, JSON_TEMPLATE_DENOTER);
}

std::filesystem::path vfm::mc::McWorkflow::getEnvmodelDir(const std::string& path_template, const std::string& filename_json_template) const
{
   return getValueForJSONKeyAsString("_ENVMODEL_PATH", path_template, filename_json_template, JSON_TEMPLATE_DENOTER);
}

std::filesystem::path McWorkflow::getGeneratedParentDir(const std::string& path_template, const std::string& filename_json_template) const
{
   return getGeneratedDir(path_template, filename_json_template).parent_path();
}

