//============================================================================================================
// C O P Y R I G H T
//------------------------------------------------------------------------------------------------------------
/// \copyright (C) 2024 Robert Bosch GmbH. All rights reserved.
//============================================================================================================
/// @file

#include "testing/interactive_testing.h"
#include "gui/gui.h"
#include "model_checking/cex_processing/mc_visualization_launchers.h"
#include "vfmacro/script.h"

#include <charconv>
#include <chrono>
#include <cmath>
#include <regex>
#include <stdio.h>
#include <string>
#include <filesystem>
#include <cstdlib>
#include <filesystem>
#include <map>
#include <mutex>
#include <optional>

using namespace vfm;
using namespace test;

namespace {
// Constructing a McWorkflow (with its formula parser) takes ~35 ms; live mode reuses one per input/output step.
const mc::McWorkflow& sharedLiveWorkflow()
{
   static const mc::McWorkflow workflow{};
   return workflow;
}

// Serializes live planner translations so that sibling packages never copy a half-written translation.
std::mutex live_planner_mutex{};

// Live mode stops each nuXmv call after this time and then writes the marker file into the package, so that
// morty can tell a timeout from a proven "no plan" (both leave an empty counterexample).
constexpr int LIVE_MC_TIMEOUT_SECONDS{ 300 };
const std::string LIVE_MC_TIMEOUT_MARKER{ "mc_timeout.txt" };

// Live mode: all packages share the same planner source, so copy an up-to-date sibling translation instead of
// running kratos again (several seconds per package, which otherwise hit the first query of every config).
bool reuseSiblingPlannerTranslation(
   const std::filesystem::path& planner_source, const std::filesystem::path& planner_smv, const std::filesystem::path& kratos_exec)
{
   std::error_code ec{};
   const std::string source_text{ StaticHelper::readFile(planner_source.string()) };
   const auto package{ std::filesystem::absolute(planner_source).parent_path() };

   for (const auto& entry : std::filesystem::directory_iterator(package.parent_path(), ec)) {
      if (!entry.is_directory() || std::filesystem::equivalent(entry.path(), package, ec)) continue;
      const auto other_source{ entry.path() / planner_source.filename() };
      const auto other_smv{ entry.path() / planner_smv.filename() };
      if (!std::filesystem::exists(other_source) || !std::filesystem::exists(other_smv)
         || std::filesystem::last_write_time(other_smv) < std::filesystem::last_write_time(other_source)
         || std::filesystem::last_write_time(other_smv) < std::filesystem::last_write_time(kratos_exec)
         || StaticHelper::readFile(other_source.string()) != source_text) continue;

      std::filesystem::copy_file(other_smv, planner_smv, std::filesystem::copy_options::overwrite_existing, ec);
      if (ec) continue;
      std::filesystem::last_write_time(planner_smv, std::filesystem::file_time_type::clock::now(), ec);
      return true;
   }

   return false;
}

// Live mode: run the C preprocessor only when the directive header of main.smv or an included file changes,
// and hand nuXmv the cached output plus the directive-free remainder (avoids "-pre cpp" on every query).
// Returns the path of the model to check, or an empty string to fall back to "-pre cpp".
std::string livePreprocessedModel(const std::string& generated_dir, const std::string& cpp_command)
{
   static std::mutex mutex{};
   static std::map<std::string, std::pair<std::string, std::string>> cache{}; // dir -> (key, preprocessed header)

   const std::string main_smv{ StaticHelper::readFile(generated_dir + "main.smv") };
   std::string includes{};
   std::vector<std::string> macros{};
   size_t header_end{ 0 };

   for (size_t pos = 0; pos < main_smv.size();) {
      const size_t eol{ (std::min)(main_smv.find('\n', pos), main_smv.size()) };
      const std::string line{ main_smv.substr(pos, eol - pos) };
      const auto first{ line.find_first_not_of(" \t\r") };

      if (first != std::string::npos && line[first] == '#') {
         header_end = eol;
         const auto tokens{ StaticHelper::split(StaticHelper::trimAndReturn(line.substr(first + 1)), " ") };
         const std::string directive{ tokens.empty() ? "" : tokens[0] };
         const auto open{ line.find('"') };
         const auto close{ open == std::string::npos ? open : line.find('"', open + 1) };

         if (directive == "include") {
            if (close == std::string::npos) return "";
            const std::string included{ generated_dir + line.substr(open + 1, close - open - 1) };
            if (!std::filesystem::exists(included)) return "";
            includes += StaticHelper::readFile(included) + '\0';
         }
         else if (directive == "define" && tokens.size() > 1) {
            macros.push_back(tokens[1]);
         }
      }

      pos = eol + 1;
   }

   if (header_end == 0) return "";

   const std::string header{ main_smv.substr(0, header_end) };
   const std::string body{ main_smv.substr(header_end) };

   for (const auto& macro : macros) {
      if (body.find(macro) != std::string::npos) return ""; // Body relies on macro expansion.
   }

   const std::string key{ header + '\0' + includes };
   std::lock_guard<std::mutex> lock{ mutex };
   auto& entry{ cache[generated_dir] };

   if (entry.first != key) {
      const std::string header_path{ generated_dir + "main_live_header.smv" };
      StaticHelper::writeTextToFile(header + "\n", header_path);
      int exit_code{};
      const std::string preprocessed{ StaticHelper::execWithSuccessCode(cpp_command + " \"" + header_path + "\"", exit_code, nullptr) };
      if (exit_code != EXIT_SUCCESS || preprocessed.empty()) {
         entry = {};
         return "";
      }
      entry = { key, preprocessed };
   }

   const std::string live_path{ generated_dir + "main_live.smv" };
   StaticHelper::writeTextToFile(entry.second + body, live_path);
   return live_path;
}
}



std::map<std::string, std::string> vfm::test::retrieveEnvModelDefinitionFromJSON(const std::string json_file, const EnvModelCachedMode cached_mode)
{
   std::map<std::string, std::string> env_model_definitions{};

   std::ifstream i{ json_file };
   nlohmann::json j{};

   if (!i.good()) {
      return {};
   }

   i >> j;

   for (auto& [key_config, value_config] : j.items()) {
      std::string env_model_definition{ cached_mode == EnvModelCachedMode::always_regenerate 
         ? NATIVE_SMV_ENV_MODEL_DENOTER_ALWAYS_REGENERATE 
         : "" };

      for (auto& [key, value] : value_config.items()) {
         std::string val_str{ nlohmann::to_string(value) };
         bool is_string{ value.type() == nlohmann::detail::value_t::string };
         std::string processed_quotes{};

         if (is_string) {
            processed_quotes = StaticHelper::replaceAll(val_str, "\\\"", "\"");
            processed_quotes = processed_quotes.substr(1, processed_quotes.size() - 2);
         }

         env_model_definition += "," + key + "=" + (is_string ? STRING_PREFIX_ENVMODEL_GEN + StaticHelper::safeString(processed_quotes) : val_str);
      }

      env_model_definition = (!env_model_definition.empty() && env_model_definition[0] == ',')
         ? env_model_definition.substr(1)
         : env_model_definition;

      env_model_definitions.insert({ key_config, env_model_definition });
   }

   return env_model_definitions;
}

struct MCScene;

std::map<std::string, std::string> getRelevantVariablesFromEnvModel(
   const std::string& env_model, std::map<std::string, std::pair<std::string, std::string>>& default_values)
{
   std::map<std::string, std::string> res{};

   // std::regex is slow on the full model; all matches are single-line and contain this marker.
   static const std::string MARKER{ "during generation of EnvModel" };
   std::string relevant_lines{};

   for (size_t pos = env_model.find(MARKER); pos != std::string::npos; pos = env_model.find(MARKER, pos)) {
      const size_t prev_newline{ env_model.rfind('\n', pos) };
      const size_t begin{ prev_newline == std::string::npos ? 0 : prev_newline + 1 };
      pos = (std::min)(env_model.find('\n', pos), env_model.size());
      relevant_lines.append(env_model, begin, pos - begin).push_back('\n');
   }

   static const std::regex variableRegex1(R"(\bFound variable (\w+) with value (\S*) during generation of EnvModel)");
   std::smatch match1;
   std::string::const_iterator searchStart1(relevant_lines.cbegin());

   while (std::regex_search(searchStart1, relevant_lines.cend(), match1, variableRegex1)) {
      res[match1[1]] = match1[2];
      //res.insert(match1[1]);
      searchStart1 = match1.suffix().first;
   }

   static const std::regex variableRegex2(R"(\bUndeclared variable (\w+) found during generation of EnvModel\. Setting to default value (\S*)\.)");
   std::smatch match2;
   std::string::const_iterator searchStart2(relevant_lines.cbegin());

   while (std::regex_search(searchStart2, relevant_lines.cend(), match2, variableRegex2)) {
      res[match2[1]] = match2[2];
      //res.insert(match2[2]);
      searchStart2 = match2.suffix().first;
   }

   static const std::regex pattern("-- Found variable (\\w+) with value (\\S*) during generation of EnvModel \\(default would be (\\S*)\\)\\.");
   std::smatch matches;

   std::string::const_iterator searchStart(relevant_lines.cbegin());
   while (std::regex_search(searchStart, relevant_lines.cend(), matches, pattern)) {
      default_values[matches[1].str()] = { matches[2].str(), matches[3].str() };
      //std::cout << "Variable: " << matches[1] << std::endl;
      //std::cout << "Value: " << matches[2] << std::endl;
      //std::cout << "Default Value: " << matches[3] << std::endl;
      //std::cout << std::endl;

      searchStart = matches.suffix().first;
   }

   return res;
}

bool checkEqual(const std::string& val_desired, const std::string& val_cached)
{
   bool equals{ true };


   const std::string actual_val_desired_orig{ StaticHelper::trimAndReturn(val_desired) };
   const std::string actual_val_cached_orig{ StaticHelper::trimAndReturn(val_cached) };
   std::string actual_val_desired{ StaticHelper::toLowerCase(actual_val_desired_orig) };
   std::string actual_val_cached{ StaticHelper::toLowerCase(actual_val_cached_orig) };

   if (actual_val_desired == "true") actual_val_desired = "1";
   if (actual_val_desired == "false") actual_val_desired = "0";
   if (actual_val_cached == "true") actual_val_cached = "1";
   if (actual_val_cached == "false") actual_val_cached = "0";

   if (StaticHelper::isParsableAsFloat(actual_val_desired)) actual_val_desired = StaticHelper::floatToStringNoTrailingZeros(std::stof(actual_val_desired));
   if (StaticHelper::isParsableAsFloat(actual_val_cached)) actual_val_cached = StaticHelper::floatToStringNoTrailingZeros(std::stof(actual_val_cached));

   if (StaticHelper::stringStartsWith(actual_val_desired, STRING_PREFIX_ENVMODEL_GEN)) { // It's a string.
      const std::string content_part{ actual_val_desired_orig.substr(STRING_PREFIX_ENVMODEL_GEN.size()) };
      actual_val_desired = StaticHelper::fromSafeString(content_part);
   }

   if (actual_val_desired != actual_val_cached) equals = false;

   return equals;
}

std::string retrievePathOfCachedEnvModel(const std::string& cached_dir, const std::string& desired_envmodel_definition)
{
   if (!cached_dir.empty() && std::filesystem::is_directory(cached_dir)) {
      std::vector<std::vector<std::string>> split_desired{};

      for (const auto& varval_desired_str : StaticHelper::split(desired_envmodel_definition.substr(2), ",")) {
         split_desired.push_back(StaticHelper::split(varval_desired_str, "="));
      }

      for (const auto& entry : std::filesystem::directory_iterator(cached_dir)) {
         if (std::filesystem::is_directory(entry)) {
            std::string path{ entry.path().string() };
            std::string envmodel_path{ path + "/EnvModel.smv" };

            if (StaticHelper::existsFileSafe(envmodel_path)) {
               // We need to check that:
               // (1) All variables defined in the new JSON have the same values as in the cached EnvModel.
               //    TODO: New variables that have never been cached before, cannot be detected for now.
               //          Problem is to identify RELEVANT new variables, since they are given via the EnvModel, 
               //          which is not generated (since we are in the process of figuring out if this is even necessary).
               //          ==> So we run into false positive cache detection.
               // (2) All variables that are NOT defined in the new JSON have default value in the cached EnvModel.

               bool equals{ true };
               std::map<std::string, std::pair<std::string, std::string>> overwritten_default_values{};
               auto config{ getRelevantVariablesFromEnvModel(StaticHelper::readFile(envmodel_path), overwritten_default_values) };

               for (const auto& varval_cached : config) {
                  std::set<std::string> all_desired_variables{};
                  const std::string var_cached{ varval_cached.first };
                  const std::string val_cached{ varval_cached.second };

                  // (1) Check if all defined new (desired) variables have the same value as the cached.
                  for (const auto& varval_desired : split_desired) {
                     if (varval_desired.size() >= 2) { // TODO: Only special case is "G" which is deprecated.
                        assert(varval_desired.size() == 2);
                        const std::string var_desired{ varval_desired[0] };
                        const std::string val_desired{ varval_desired[1] };
                        all_desired_variables.insert(var_desired);

                        if (var_desired == var_cached) {
                           equals = equals && checkEqual(val_desired, val_cached);
                           if (!equals) break;
                        }
                     }
                  }

                  // (2) Check if undefined new variables have default value in cached EnvModel.
                  if (!all_desired_variables.count(var_cached)) { // We check only the overwritten values in the cached EnvModel.
                     if (overwritten_default_values.count(var_cached)) { // The non-overwritten default values match the non-defined new values.
                        std::pair<std::string, std::string> value_and_default_value_cached{ overwritten_default_values.at(var_cached) };
                        assert(val_cached == value_and_default_value_cached.first);
                        equals = equals && checkEqual(value_and_default_value_cached.first, value_and_default_value_cached.second);
                     }
                  }

                  if (!equals) break;
               }

               if (equals) return path;
            }
         }
      }
   }

   return ""; // No cached env model found.
}

std::string getFirstFreeCachedDirPath(const std::string& cached_dir)
{
   static const std::string CACHED_BASE_NAME{ "cached_" };

   for (int i = 0;; i++) {
      std::string name{ cached_dir + "/" + CACHED_BASE_NAME + std::to_string(i) };

      if (!StaticHelper::existsFileSafe(name)) {
         return name;
      }
   }
}

const static std::string GENERAL_MESSAGE{ "I will delete the cached folder." };

void removeAndCopyHelper(const std::filesystem::path& cached_path, const std::filesystem::path& template_path)
{
   const std::filesystem::path envmodel_include_path{ template_path / ENVMODEL_INCLUDES_FILENAME };
   const std::filesystem::path cached_envmodel_include_path{ cached_path / ENVMODEL_INCLUDES_FILENAME };

   StaticHelper::removeAllFilesSafe(cached_path);
   StaticHelper::createDirectoriesSafe(cached_path);

   try {
      std::filesystem::copy(envmodel_include_path, cached_envmodel_include_path);
   }
   catch (const std::exception& e) {
      Failable::getSingleton()->addError("Could not copy '" + envmodel_include_path.string() + "' to '" + cached_envmodel_include_path.string() + "'. " + GENERAL_MESSAGE);
      StaticHelper::removeAllFilesSafe(cached_path);
   }

   std::string includes_str{ StaticHelper::readFile(cached_envmodel_include_path.string()) };
   includes_str = StaticHelper::removeComments(includes_str);
   includes_str = StaticHelper::removeBlankLines(includes_str);

   for (const auto& file_name : StaticHelper::split(includes_str, "\n")) {
      if (!file_name.empty()) {
         std::filesystem::path file{ template_path / StaticHelper::trimAndReturn(file_name) };
         try {
            std::filesystem::copy(file, cached_path);
         }
         catch (const std::exception& e) {
            Failable::getSingleton()->addError("Could not copy '" + file.string() + "' to '" + cached_path.string() + "'. " + GENERAL_MESSAGE);
            StaticHelper::removeAllFilesSafe(cached_path);
         }
      }
   }
}

void checkForChangedEnvModelTemplatesAndPossiblyReCreateCache(const std::filesystem::path& cached_path, const std::filesystem::path& template_path, const std::string& gui_name)
{
   if (!StaticHelper::existsFileSafe(cached_path)) { // Create cached dir if missing.
      Failable::getSingleton(gui_name)->addNote("Cache not found, creating one in '" + cached_path.string() + "'.");
      StaticHelper::createDirectoriesSafe(cached_path, false);
   }

   if (!isCacheUpToDateWithTemplates(cached_path, template_path, gui_name)) {
      Failable::getSingleton(gui_name)->addNote("Cached template files in '" + cached_path.string() + "' are out of date. " + GENERAL_MESSAGE);
      removeAndCopyHelper(cached_path, template_path);
      checkForChangedEnvModelTemplatesAndPossiblyReCreateCache(cached_path, template_path, gui_name);
   }
}

bool vfm::test::isCacheUpToDateWithTemplates(const std::filesystem::path& cached_path, const std::filesystem::path& template_path, const std::string& gui_name)
{
   if (!StaticHelper::existsFileSafe(cached_path)) return true; // If there is no cache, it's an "up-to-date" cornercase. All will be generated from scratch in next run.

   const std::filesystem::path envmodel_include_path{ template_path / ENVMODEL_INCLUDES_FILENAME };
   const std::filesystem::path cached_envmodel_include_path{ cached_path / ENVMODEL_INCLUDES_FILENAME };

   if (StaticHelper::existsFileSafe(cached_envmodel_include_path)) { // Check if EnvModel_IncludeFiles.txt exists...
      if (StaticHelper::existsFileSafe(envmodel_include_path)) {
         // First check if include files are equal.
         std::string template_contents{ StaticHelper::readFile(envmodel_include_path.string()) };
         std::string cached_contents{ StaticHelper::readFile(cached_envmodel_include_path.string()) };
         
         if (template_contents != cached_contents) { // If not equal, cache is corrupt and needs to be re-created.
            Failable::getSingleton(gui_name)->addNote("Template INCLUDES file '" + envmodel_include_path.string() + "' differs from cached version '" + cached_envmodel_include_path.string() + "'.");
            return false;
         }
      }
      else {
         Failable::getSingleton(gui_name)->addError("Template INCLUDES file '" + envmodel_include_path.string() + "' not found. Something is wrong.");
      }


      std::string includes_str{ StaticHelper::readFile(cached_envmodel_include_path.string()) };
      includes_str = StaticHelper::removeComments(includes_str);
      includes_str = StaticHelper::removeBlankLines(includes_str);

      for (const auto& file_name_raw : StaticHelper::split(includes_str, "\n")) {
         const std::string file_name{ StaticHelper::trimAndReturn(file_name_raw) };
         if (!file_name.empty()) {
            const std::filesystem::path file_on_cache_side{ cached_path / file_name };
            const std::filesystem::path file_on_template_side{ template_path / file_name };

            if (StaticHelper::existsFileSafe(file_on_cache_side)) { // ...and, in then, if all the include files listed therein exist on cache side.
               if (StaticHelper::existsFileSafe(file_on_template_side)) { // If existing, look if contents are equal.
                  std::string template_contents{ StaticHelper::readFile((template_path / file_name).string()) };
                  std::string cached_contents{ StaticHelper::readFile((cached_path / file_name).string()) };

                  if (template_contents != cached_contents) { // If not equal, cache is corrupt and needs to be re-created.
                     Failable::getSingleton(gui_name)->addNote("Template file '" + file_on_template_side.string() + "' differs from cached version '" + file_on_cache_side.string() + "'.");
                     return false;
                  }
               }
               else { // File missing on template side.
                  Failable::getSingleton(gui_name)->addError("Template file '" + file_on_template_side.string() + "' not found. Something is wrong.");
               }
            }
            else {
               Failable::getSingleton(gui_name)->addNote("Template file '" + file_on_template_side.string() + "' has no cached version.");
               return false;
            }
         }
      }
   }
   else {
      return false;
   }

   return true;
}

void cleanUpCache(const std::string& gui_name, const std::string& cache_dir)
{ // Removes broken cache folders (particularly those that have been aborted before termination).
   Failable::getSingleton(gui_name)->addNote("Looking for broken cache entries...");

   const std::vector<std::string> required_files{ "EnvModel.smv", "main.smv", "planner.cpp_combined.k2", "script.cmd" };
   int cnt{ 0 };
   int broken{ 0 };

   if (StaticHelper::existsFileSafe(cache_dir)) {
      for (const auto& folder : std::filesystem::directory_iterator(cache_dir)) {
         if (std::filesystem::is_directory(folder)) {
            bool fine{ true };

            for (const auto& filename : required_files) {
               fine = fine && StaticHelper::existsFileSafe(folder / std::filesystem::path(filename));
            }

            if (fine) {
               Failable::getSingleton()->addDebug("Cache folder '" + StaticHelper::absPath(folder.path().string()) + "' is fine.");
            }
            else {
               Failable::getSingleton(gui_name)->addNote("Found broken cache folder '" + StaticHelper::absPath(folder.path().string()) + "'. I will delete it.");
               StaticHelper::removeAllFilesSafe(folder, false);
               broken++;
            }

            cnt++;
         }
      }
   }

   const std::string summary{ broken > 0 ? std::to_string(broken) + "/" + std::to_string(cnt) + " were broken and had to be deleted" : "All " + std::to_string(cnt) + " were fine"};

   Failable::getSingleton(gui_name)->addNote("Finished looking for broken cache entries. (" + summary + ".)");
}

std::string vfm::test::doParsingRun(
   const std::pair<std::string, std::string>& envmodel_definition,
   const std::string& root_dir,
   const std::string& envmodel_tpl,
   const std::string& planner_path,
   const std::string& target_dir,
   const std::string& cached_dir,
   const std::string& path_to_template_json,
   const std::filesystem::path& template_dir,
   const std::string& gui_name
)
{
   const bool HAS_ENVMODEL{ !envmodel_definition.first.empty() || !envmodel_definition.second.empty() };
   cleanUpCache(gui_name, cached_dir);

   std::string target_dir_without_trailing_slashes{ target_dir };

   while (!target_dir_without_trailing_slashes.empty() && target_dir_without_trailing_slashes.back() == '/') {
      target_dir_without_trailing_slashes.pop_back();
   }

   std::string full_target_path{ root_dir + "/" + target_dir_without_trailing_slashes + envmodel_definition.first + "/" };
   Failable::getSingleton(gui_name)->addNote("Generating EnvModel based on config '" + envmodel_definition.first + (envmodel_definition.first.empty() ? "<noname>" : "") + "'.");

   StaticHelper::createDirectoriesSafe(full_target_path, false);

   CppParser::TARGET_PATH_FOR_MORTY_GUY_PROGRESS = full_target_path;

   std::string env_model_description{
      NATIVE_SMV_ENV_MODEL_DENOTER_OPEN
      + envmodel_definition.second
      + NATIVE_SMV_ENV_MODEL_DENOTER_CLOSE
      + root_dir
      + "/"
      + envmodel_tpl
   };

   std::string includes_file_path{
      root_dir
      + "/"
      + planner_path
   };

   checkForChangedEnvModelTemplatesAndPossiblyReCreateCache(cached_dir, template_dir, gui_name);

   std::string generated_dir{ cached_dir.empty() ? full_target_path : getFirstFreeCachedDirPath(cached_dir) };
   std::string generated_file{ generated_dir + "/planner.cpp"};
   std::string existing_path{ retrievePathOfCachedEnvModel(cached_dir, env_model_description) };
   const bool uses_cached_envmodel{ !existing_path.empty() };

   if (existing_path.empty()) {
      StaticHelper::createDirectoriesSafe(generated_dir, false);

      bool success{ performFSMCodeGeneration(
         includes_file_path.c_str(),
         HAS_ENVMODEL ? env_model_description.c_str() : "",
         generated_file.c_str(),
         path_to_template_json.c_str(),
         // TODO: This needs to be input from actual command line.
         "\
// #vfm-option[[ target_mc << kratos ]] \
// #vfm-option[[ optimization_mode << inner_only ]] \
// #vfm-option[[ general_mode << regular ]] \
// #vfm-option[[ create_additional_files << none ]]" // Command line input.
      ) };

      existing_path = StaticHelper::removeLastFileExtension(generated_file, "/");
      ScaleDescription::createTimescalingFile(existing_path);
   }
   else {
      Failable::getSingleton(gui_name)->addNote("Using cached EnvModel found in '" + existing_path + "'.");
   }

   if (!cached_dir.empty()) {
      auto dir_source{ StaticHelper::absPath(existing_path) };
      auto dir_target{ StaticHelper::absPath(full_target_path) };

      if (!StaticHelper::existsFileSafe(dir_source)) Failable::getSingleton(gui_name)->addError("Directory does not exist: '" + dir_source + "'.");
      if (!StaticHelper::existsFileSafe(dir_target)) Failable::getSingleton(gui_name)->addError("Directory does not exist: '" + dir_target + "'.");

      try {
         if (isMortyLiveMode()) {
            for (const auto& entry : std::filesystem::directory_iterator(dir_source)) {
               const auto name{ entry.path().filename() };
               if (entry.path().extension() == ".log" || name == "templates_archive" || name == "git_patch.txt") continue;
               std::filesystem::copy(entry.path(), std::filesystem::path(dir_target) / name,
                  std::filesystem::copy_options::recursive | std::filesystem::copy_options::overwrite_existing);
            }
         } else {
            std::filesystem::copy(dir_source, dir_target, std::filesystem::copy_options::recursive | std::filesystem::copy_options::overwrite_existing);
         }
      }
      catch (const std::exception& e) {
         Failable::getSingleton()->addWarning("Could not copy from '" + dir_source + "' to '" + dir_target + "'.");
      }
   }

   if (uses_cached_envmodel && !path_to_template_json.empty()) {
      const std::filesystem::path json_tpl_path{ path_to_template_json };
      mc::McWorkflow{}.regenerateScriptAndSpec(
         StaticHelper::removeLastFileExtension(full_target_path, "/"),
         envmodel_definition.first,
         template_dir.string(),
         json_tpl_path.parent_path().string(),
         json_tpl_path.filename().string());
   }

   return full_target_path;
}

void vfm::test::termnate() {
   std::cout << std::endl << "<TERMINATED>" << std::endl;

   #ifdef _WIN32
      //std::cin.get(); // Prevent Windows from closing the terminal immediately after termination.
   #endif

   std::exit(0);
}

void vfm::test::runInterpreter()
{
   std::string s = "println(\"---\nw-vfm-i, your werycool-vfm-interpreter.\n---\n\")";
   //s = "0";
   auto parser = SingletonFormulaParser::getInstance();
   auto data = std::make_shared<DataPack>();
   auto rules = std::make_shared<std::map<std::string, std::map<int, std::set<MetaRule>>>>(parser->getAllRelevantSimplificationRulesOrMore());
   bool simplify_runtime = false;
   bool simplify_hardcoded = false;
   bool print_simplification_trace = true;

   StaticHelper::addNDetDummyFunctions(parser, data);

   while (s != "#exit") {
      if (s == "#sr" || s == "#s") {
         simplify_runtime = !simplify_runtime;
         std::cout << "simplify_runtime set to: " << simplify_runtime << " (" << HIGHLIGHT_COLOR << MetaRule::countMetaRules(*rules) << " rules" << RESET_COLOR << ")" << std::endl;

         if (s != "#s") {
            std::cout << std::endl;
            std::getline(std::cin, s);
            continue;
         }
      }

      if (s == "#sh" || s == "#s") {
         simplify_hardcoded = !simplify_hardcoded;
         std::cout << "simplify_hardcoded set to: " << simplify_hardcoded << std::endl << std::endl;
         std::getline(std::cin, s);
         continue;
      }

      if (s == "#c") {
         std::cout << "Clearing all " << HIGHLIGHT_COLOR << MetaRule::countMetaRules(*rules) << RESET_COLOR << " runtime simplification rules." << std::endl << std::endl;
         rules->clear();
         std::getline(std::cin, s);
         continue;
      }

      if (s == "#l") {
         for (const auto& rules_per_stage : MetaRule::getMetaRulesByStage(*rules)) {
            std::cout << std::endl <<"STAGE " << std::to_string(rules_per_stage.first) << std::endl;
            std::cout << "=========" << std::endl;
            for (const auto& rules_by_op : rules_per_stage.second) {
               for (const auto& rules_by_op_arg_num : rules_by_op.second) {
                  for (const auto& rule : rules_by_op_arg_num.second) {
                     std::cout << rule.serialize() << std::endl;
                  }
               }
            }
         }

         std::cout << "Overall " << HIGHLIGHT_COLOR << MetaRule::countMetaRules(*rules) << RESET_COLOR << " runtime simplification rules." << std::endl << std::endl;
         std::getline(std::cin, s);
         continue;
      }

      if (s == "#d") {
         print_simplification_trace = !print_simplification_trace;
         std::cout << "Debug mode set to " << HIGHLIGHT_COLOR << print_simplification_trace << RESET_COLOR << "." << std::endl << std::endl;
         std::getline(std::cin, s);
         continue;
      }

      if (s == "#r") {
         rules = std::make_shared<std::map<std::string, std::map<int, std::set<MetaRule>>>>(parser->getAllRelevantSimplificationRulesOrMore());
         std::cout << "Reset runtimes rules to " << HIGHLIGHT_COLOR << MetaRule::countMetaRules(*rules) << RESET_COLOR << " rules." << std::endl << std::endl;
         std::getline(std::cin, s);
         continue;
      }

      if (s == "#cls") {
         for (int i = 0; i < 10000; i++) {
            std::cout << std::endl;
         }

         std::getline(std::cin, s);
         continue;
      }

      if (s == "#data") {
         std::cout << data->toString() << std::endl;
         std::getline(std::cin, s);
         continue;
      }

      if (s == "#heap") {
         std::cout << data->toStringHeap() << std::endl;
         std::getline(std::cin, s);
         continue;
      }

      if (StaticHelper::stringContains(s, FROM_TO_SYMBOL)) {
         MetaRule m(s, 10); // Default stage to 10. Will be overriden by optional "$i" notation at the end of the rule string.
         m.convertVeriablesToMetas();
         std::string op_name{ m.getFrom()->getOptor() };
         int arg_num{ m.getFrom()->getOpStruct().arg_num };

         rules->insert({ op_name, {} });
         rules->at(op_name).insert({arg_num, {}});
         rules->at(op_name).at(arg_num).insert(m);
         std::cout << "Adding meta rule '" << HIGHLIGHT_COLOR << m.serialize() << RESET_COLOR << "' to runtime rule set (" + HIGHLIGHT_COLOR + "now " << MetaRule::countMetaRules(*rules) << " rules" + RESET_COLOR + ")." << std::endl << std::endl;
         std::cout << code_block::CodeGenerator::createCodeFromMetaRuleString(m, code_block::CodeGenerationMode::negative, "rule", false, "parser", parser) << std::endl << std::endl;
         std::getline(std::cin, s);
         continue;
      }

      auto fmla = MathStruct::parseMathStruct(s, parser, data)->toTermIfApplicable();
      std::cout << fmla->serializePlainOldVFMStyle() << "\t(parsed)" << std::endl;
      auto simplified_math_struct = _val(0);
      auto simplified_hard_coded = _val(1);
      //auto simplified_hard_coded_vf = _val(2);
      StaticHelper::createImageFromGraphvizDot(fmla->generateGraphvizWithFatherFollowing(0, true), "parsed");
      auto fmla2 = MathStruct::flattenFormula(fmla);
      std::cout << fmla2->serialize() << "\t(flattened)" << std::endl;

      if (simplify_runtime) {
         std::chrono::steady_clock::time_point begin_math_struct = std::chrono::steady_clock::now();
         simplified_math_struct = MathStruct::simplify(fmla->copy(), print_simplification_trace, nullptr, false, nullptr, rules); // Simp MathStruct
         std::chrono::steady_clock::time_point end_math_struct = std::chrono::steady_clock::now();
         //simplified_math_struct->checkIfAllChildrenHaveConsistentFather();
         //simplified_math_struct->setPrintFullCorrectBrackets(true);
         std::cout << simplified_math_struct->serializePlainOldVFMStyle() << "\t(simplified_runtime: " << std::chrono::duration_cast<std::chrono::microseconds>(end_math_struct - begin_math_struct).count() << " micros)" << std::endl;
         StaticHelper::createImageFromGraphvizDot(simplified_math_struct->generateGraphvizWithFatherFollowing(0, false), "simplified_runtime");
      }
      else {
         StaticHelper::createImageFromGraphvizDot("digraph G {NONE [shape=diamond,color=red,style=filled]}", "simplified_runtime");
      }

      if (simplify_hardcoded) {
         std::chrono::steady_clock::time_point begin_hard_coded = std::chrono::steady_clock::now();
         simplified_hard_coded = simplification::simplifyFast(fmla->copy());                 // Simp HardCoded
         std::chrono::steady_clock::time_point end_hard_coded = std::chrono::steady_clock::now();
         //std::chrono::steady_clock::time_point begin_hard_coded_vf = std::chrono::steady_clock::now();
         //simplified_hard_coded_vf = simplification::simplifyVeryFast(fmla->copy());                 // Simp HardCoded
         //std::chrono::steady_clock::time_point end_hard_coded_vf = std::chrono::steady_clock::now();
         simplified_hard_coded->checkIfAllChildrenHaveConsistentFatherQuiet();
         //simplified_hard_coded_vf->checkIfAllChildrenHaveConsistentFather();
         //simplified_hard_coded->setPrintFullCorrectBrackets(true);
         std::cout << simplified_hard_coded->serializePlainOldVFMStyle() << "\t(simplified_hard_coded:   " << std::chrono::duration_cast<std::chrono::microseconds>(end_hard_coded - begin_hard_coded).count() << " micros)" << std::endl;
         StaticHelper::createImageFromGraphvizDot(simplified_hard_coded->generateGraphvizWithFatherFollowing(0, false), "simplified_hardcoded");
         //std::cout << simplified_hard_coded_vf->serializePlainOldVFMStyle() << "\t(simplified_very_fast:   " << std::chrono::duration_cast<std::chrono::microseconds>(end_hard_coded_vf - begin_hard_coded_vf).count() << " micros)" << std::endl << std::endl;
         //StaticHelper::createImageFromGraphvizDot(simplified_hard_coded_vf->generateGraphvizWithFatherFollowing(0, false), "simplified_hardcoded_vf");
      }
      else {
         StaticHelper::createImageFromGraphvizDot("digraph G {NONE [shape=diamond,color=red,style=filled]}", "simplified_hardcoded");
      }

      if (simplify_runtime && simplify_hardcoded &&
         !simplified_math_struct->isStructurallyEqual(simplified_hard_coded)
            //|| !simplified_math_struct->isStructurallyEqual(simplified_hard_coded_vf))
         ) {
         Failable::getSingleton()->addError("Simplified formulas differ.");
      }

      std::cout << fmla->eval(data, parser) << std::endl << std::endl;
      std::getline(std::cin, s);
   }
}

void vfm::test::loopKratos()
{
   std::string file_content{};

   for (;;) {
      std::ifstream t("../examples/cpp_parsing/kratos/test_code.c");
      std::string str((std::istreambuf_iterator<char>(t)), std::istreambuf_iterator<char>());

      if (file_content != str) {
         performFSMCodeGeneration(
            "../examples/cpp_parsing/kratos/vfm-includes-kratos.txt",
            //(NATIVE_SMV_ENV_MODEL_DENOTER_OPEN + "3G../examples/env_model_devel/generator/EnvModel_ICars_WithViper.tpl").c_str(),
            "",
            "../examples/cpp_parsing/generated_kratos/kratos.cpp",
            "", // tpl.json placeholder.
            "" // Command line input.
         );
      }

      file_content = str;
      std::this_thread::sleep_for(std::chrono::milliseconds(1000));
   }
}

// Instantiation of the command line parser for running the MC workflow.
// Required inputs.
const std::string CMD_MODE{ "--mode" };

const std::string MODE_PARSER{ "parser" };
const std::string MODE_MC{ "mc" };
const std::string MODE_CEX{ "cex" };
const std::string MODE_GUI{ "gui" };

// Optional inputs (with default values).
const std::string CMD_DIR_ROOT{ "--rootdir" };
const std::string CMD_DIR_TARGET{ "--targetdir" };
const std::string CMD_ENV_MODEL_JSON_FILE{ "--env-model-json-file" };
const std::string CMD_ENV_MODEL_TEMPLATE{ "--env-model-template-file" };
const std::string CMD_PLANNER_FILENAME{ "--planner-include-file" };
const std::string CMD_MAIN_TEMPLATE{ "--main-template-file" };
const std::string CMD_CACHE_DIR{ "--chache-dir" };
const std::string CMD_CEX_FILE{ "--cex-file-name" };
const std::string CMD_EXECUTE_SCRIPT{ "--execute-script" };

#ifdef _WIN32
const std::string CMD_CPP_EXEC{ "--path-to-cpp" };
#endif

const std::string CMD_HELP{ "--help" };

InputParser vfm::test::createInputParserForMC(int& argc, char** argv)
{
   InputParser parser{ argc, argv };

   parser.addParameter(CMD_DIR_ROOT, "directory to read input files from");

   parser.addParameter(CMD_DIR_ROOT, "directory to read input files from", ".");
   parser.addParameter(CMD_DIR_TARGET, "directory for generated files, realtive to '" + CMD_DIR_ROOT + "'", "generated");
   parser.addParameter(CMD_ENV_MODEL_JSON_FILE, "config json for environment model definition, relative to '" + CMD_DIR_ROOT + "'", "envmodel_config.json");
   parser.addParameter(CMD_JSON_TEMPLATE_FILE_NAME, "filename of the main json template file", "envmodel_config.tpl.json");
   parser.addParameter(CMD_TEMPLATE_DIR_PATH, "template dir, relative to '" + CMD_DIR_ROOT + "'", "../src/templates");
   parser.addParameter(CMD_ENV_MODEL_TEMPLATE, "path to the env model template file, relative to '" + CMD_DIR_ROOT + "'", "EnvModel.tpl");
   parser.addParameter(CMD_PLANNER_FILENAME, "path to the planner include file, relative to '" + CMD_DIR_ROOT + "'", "vfm-includes-planner.txt");
   parser.addParameter(CMD_MAIN_TEMPLATE, "path to the main template file, relative to '" + CMD_DIR_ROOT + "'", "main.tpl");
   parser.addParameter(CMD_CACHE_DIR, "path to the cache directory, relative to '" + CMD_DIR_ROOT + "'", "./tmp");
   parser.addParameter(CMD_CEX_FILE, "name of counterexample file in SMV format", "debug_trace_array.txt");
   parser.addParameter(CMD_NUXMV_EXEC, "path to NUXMV executable", "nuxmv.exe");
   parser.addParameter(CMD_KRATOS_EXEC, "path to KRATOS executable", "kratos.exe");
   parser.addFlag(CMD_EXECUTE_SCRIPT, "if script expansion for file 'script.txt' is to be run");
#ifdef _WIN32
   parser.addParameter(CMD_CPP_EXEC, "path to CPP preprocessor executable", "cpp.exe");
#endif
   parser.addFlag(CMD_HELP, "shows parameter values and help");

   parser.addParameter(CMD_MODE, "general run mode, '" + MODE_PARSER + "' or '" + MODE_MC + "' or '" + MODE_CEX + "' or '" + MODE_GUI + "'");

   return parser;
}
// EO Instantiation of the command line parser for running the MC workflow.

int vfm::test::artifactRun(int argc, char* argv[])
{
   InputParser inputs{ createInputParserForMC(argc, argv) };
   bool success{ true };

   if (inputs.getCmdOption(CMD_HELP) != "true" && inputs.getCmdOption(CMD_EXECUTE_SCRIPT) != "true") inputs.triggerErrorifAnyArgumentMissing();

   if (inputs.getCmdOption(CMD_HELP) == "true") {
      inputs.addNote("vfm is a library for Model Checking of ADAS software.");
      inputs.addNote("Run without parameters for GUI mode or use the below command line parameters, particularly '--mode' for specific run modes.");
      inputs.printArgumentsForMC();
      return EXIT_SUCCESS;
   }

   if (inputs.getCmdOption(CMD_EXECUTE_SCRIPT) == "true") {
      const std::string path{ inputs.getCmdOption(CMD_DIR_ROOT) + "/" + "script.txt" };
      const std::string template_path{ inputs.getCmdOption(CMD_TEMPLATE_DIR_PATH) + "/" + "script_immediate.tpl" };
      std::cout << "Processing script in '" + StaticHelper::absPath(path) + "'." << std::endl;

      if (!StaticHelper::existsFileSafe(path)) {
         std::cerr << "File '" + path + "' not found. Generating one from template '" + template_path + "'." << std::endl;
         std::filesystem::copy_file(template_path, path);
      }

      const std::string script{ StaticHelper::readFile(path)};
      auto data = std::make_shared<DataPack>();
      auto parser = SingletonFormulaParser::getInstance();

      std::cout << "Script expanded to:\n--------------------\n" << macro::Script::processScript(script, macro::Script::DataPreparation::none, false, data, parser) << std::endl;

      return EXIT_SUCCESS;
   }

   if (inputs.hasErrorOccurred()) {
      inputs.printArgumentsForMC();
      return EXIT_FAILURE;
   }

   if (inputs.getCmdMultiOption(CMD_MODE).count(MODE_GUI)) {
      MCScene mc_scene{ inputs };
      return mc_scene.getFlRunInfo();
   }

   std::string generated_dir{ inputs.getCmdOption(CMD_DIR_ROOT) + "/" + inputs.getCmdOption(CMD_DIR_TARGET) + "/" };

   if (inputs.getCmdMultiOption(CMD_MODE).count(MODE_PARSER)) // *** Parsing and EnvModel generation ***
   {
      StaticHelper::createDirectoriesSafe(inputs.getCmdOption(CMD_DIR_TARGET), false);

      auto env_model_definitions{ retrieveEnvModelDefinitionFromJSON(inputs.getCmdOption(CMD_ENV_MODEL_JSON_FILE), EnvModelCachedMode::use_cached_if_available) };

      //if (env_model_definitions.size() > 1) { // TODO: This error message makes sense, but needs to be done differently, because mode "all" will also yield "parser" here.
      //   Failable::getSingleton()->addFatalError("More than one (" + std::to_string(env_model_definitions.size()) + ") env model configs found, but mode is '" + MODE_PARSER + "'. Only 'parser' is allowed for generation of multiple configurations.");
      //}

      std::vector<std::string> generated_paths{};
      std::map<EnvModelConfig, std::string> env_model_configs{};
      std::set<std::string> relevant_variables{};

      if (env_model_definitions.empty()) {
         env_model_definitions.insert({ "", "" });
      }

      for (const auto& envmodel_definition : env_model_definitions) {
         std::string actual_generated_path{ doParsingRun(
            envmodel_definition,
            inputs.getCmdOption(CMD_DIR_ROOT),
            inputs.getCmdOption(CMD_ENV_MODEL_TEMPLATE),
            inputs.getCmdOption(CMD_PLANNER_FILENAME),
            inputs.getCmdOption(CMD_DIR_TARGET),
            inputs.getCmdOption(CMD_CACHE_DIR), // This is the cached path.
            "", // tpl json placeholder.
            inputs.getCmdOption(CMD_TEMPLATE_DIR_PATH), // JSON template path. TODO: Should be separated envmodel folder, derived directly from json.
            "no-gui")};

         generated_paths.push_back(actual_generated_path);
         success = success && !actual_generated_path.empty();
      }

      std::string paths{};
      for (const auto& path : generated_paths) {
         paths += path + "\n";
      }
      
      StaticHelper::createDirectoriesSafe(inputs.getCmdOption(CMD_DIR_TARGET), false);
      StaticHelper::writeTextToFile(paths, inputs.getCmdOption(CMD_DIR_TARGET) + "generated_paths.txt");
   }

   if (success && inputs.getCmdMultiOption(CMD_MODE).count(MODE_MC)) { // *** Model Checking ***
      std::string kratos_fulldir{ inputs.getCmdOption(CMD_DIR_ROOT) + "/" + inputs.getCmdOption(CMD_KRATOS_EXEC) };
      std::string nuxmv_fulldir{ inputs.getCmdOption(CMD_DIR_ROOT) + "/" + inputs.getCmdOption(CMD_NUXMV_EXEC) };

#ifdef _WIN32
      std::string cpp_fulldir{ inputs.getCmdOption(CMD_DIR_ROOT) + "/" + inputs.getCmdOption(CMD_CPP_EXEC) };
      kratos_fulldir = StaticHelper::replaceAll(kratos_fulldir, "/", "\\");
      cpp_fulldir = StaticHelper::replaceAll(cpp_fulldir, "/", "\\");
      nuxmv_fulldir = StaticHelper::replaceAll(nuxmv_fulldir, "/", "\\");
      //std::string command_cpp{ "set CPP=" + cpp_fulldir };
#endif
      std::filesystem::path kratos_exec{ kratos_fulldir };
      std::filesystem::path nuxmv_exec{ nuxmv_fulldir };

      try {
         std::filesystem::permissions(kratos_exec, std::filesystem::perms::owner_all);
         std::filesystem::permissions(nuxmv_exec, std::filesystem::perms::owner_all);
      }
      catch (std::exception& e) {
         Failable::getSingleton()->addError("Could not set permissions for '" + nuxmv_fulldir + "' or '" + kratos_fulldir + "'.");
      }

      std::string command_kratos{ kratos_fulldir
         + " -trans_output_format=nuxmv-module -trans_enum_mode=symbolic -output_file=\"" 
         + generated_dir + "planner.cpp_combined.k2.smv\""
         + " \"" + generated_dir + "planner.cpp_combined.k2\""};

      // Since nuXmv 2.2.0 the binary is dynamically linked and ships its shared libraries in a
      // sibling "lib" folder (libnuxmv.so, libgmp, libedit, libicu*, ...). Point LD_LIBRARY_PATH
      // at that folder so the model checker can find them (equivalent to the vendor's nuXmv.sh
      // wrapper). Only needed on Linux; the command runs through a shell (popen), so an env-var
      // prefix is sufficient. Older, statically-linked binaries simply have no lib/ folder and
      // are invoked unchanged.
      std::string nuxmv_invocation{ nuxmv_fulldir };
#if defined(__linux__)
      if (isMortyLiveMode()) nuxmv_invocation = "timeout --foreground --signal=TERM --kill-after=1s "
         + std::to_string(LIVE_MC_TIMEOUT_SECONDS) + "s " + nuxmv_invocation;
      const std::filesystem::path nuxmv_lib_dir{ nuxmv_exec.parent_path() / "lib" };
      if (std::filesystem::is_directory(nuxmv_lib_dir)) {
         const std::string lib_dir_str{ nuxmv_lib_dir.generic_string() };
         nuxmv_invocation = "LD_LIBRARY_PATH=\"" + lib_dir_str + "${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}\" " + nuxmv_invocation;
      }
#endif

      std::string command_nuxmv{ nuxmv_invocation
         + " -int -pre cpp -source " + generated_dir + "script.cmd " + generated_dir + "main.smv"};

      inputs.addNote("RUNNING KRATOS with command '" + command_kratos + "'.");
      int success_code_kratos{};
      int success_code_nuxmv{};
      const std::filesystem::path planner_source{ generated_dir + "planner.cpp_combined.k2" };
      const std::filesystem::path planner_smv{ generated_dir + "planner.cpp_combined.k2.smv" };
      const bool reuse_planner{ isMortyLiveMode()
         && std::filesystem::exists(planner_source) && std::filesystem::exists(planner_smv)
         && std::filesystem::last_write_time(planner_smv) >= std::filesystem::last_write_time(planner_source)
         && std::filesystem::last_write_time(planner_smv) >= std::filesystem::last_write_time(kratos_exec) };
      const auto runtime_log{ isMortyLiveMode() ? nullptr : std::make_shared<std::string>(generated_dir + "/mc_runtimes.txt") };
      if (!reuse_planner) {
         std::unique_lock<std::mutex> planner_lock{ live_planner_mutex, std::defer_lock };
         if (isMortyLiveMode()) planner_lock.lock();
         if (!isMortyLiveMode() || !reuseSiblingPlannerTranslation(planner_source, planner_smv, kratos_exec)) {
            StaticHelper::execWithSuccessCode(command_kratos, success_code_kratos, runtime_log);
         }
         if (isMortyLiveMode() && success_code_kratos != EXIT_SUCCESS) {
            StaticHelper::removeFileSafe(planner_smv);
            StaticHelper::writeTextToFile("", generated_dir + inputs.getCmdOption(CMD_CEX_FILE));
            inputs.addError("Live planner translation failed in '" + generated_dir + "'.");
            return EXIT_FAILURE;
         }
      }

      if (isMortyLiveMode()) {
#ifdef _WIN32
         const std::string cpp_command{ cpp_fulldir };
#else
         const char* cpp_env{ std::getenv("CPP") };
         const std::string cpp_command{ cpp_env && *cpp_env ? cpp_env : "cpp" };
#endif
         const std::string live_model{ livePreprocessedModel(generated_dir, cpp_command) };
         if (!live_model.empty()) {
            command_nuxmv = nuxmv_invocation + " -int -source " + generated_dir + "script.cmd " + live_model;
         }
      }

#ifdef _WIN32
      inputs.addNote("SETTING CPP PATH TO '" + cpp_fulldir + "'");
      _putenv(("CPP=" + cpp_fulldir + "").c_str());
#endif

      inputs.addNote("RUNNING NUXMV with command '" + command_nuxmv + "'.");
      const auto nuxmv_start{ std::chrono::steady_clock::now() };
      std::string result{ isMortyLiveMode()
         ? StaticHelper::execWithoutShell(command_nuxmv, success_code_nuxmv, LIVE_MC_TIMEOUT_SECONDS)
         : StaticHelper::execWithSuccessCode(command_nuxmv, success_code_nuxmv, runtime_log) };
      if (isMortyLiveMode() && (success_code_kratos != EXIT_SUCCESS || success_code_nuxmv != EXIT_SUCCESS)) {
         StaticHelper::writeTextToFile("", generated_dir + inputs.getCmdOption(CMD_CEX_FILE));
         // A failed call that lasted the whole limit was stopped by it (GNU timeout on Linux, execWithoutShell on Windows).
         if (success_code_nuxmv != EXIT_SUCCESS
            && std::chrono::steady_clock::now() - nuxmv_start >= std::chrono::seconds(LIVE_MC_TIMEOUT_SECONDS)) {
            StaticHelper::writeTextToFile(std::to_string(LIVE_MC_TIMEOUT_SECONDS), generated_dir + LIVE_MC_TIMEOUT_MARKER);
            inputs.addError("Live model-checking job timed out after " + std::to_string(LIVE_MC_TIMEOUT_SECONDS)
               + " s in '" + generated_dir + "'.");
         }
         else {
            inputs.addError("Live model-checking job failed in '" + generated_dir + "'.");
         }
         return EXIT_FAILURE;
      }
      StaticHelper::writeTextToFile(result, generated_dir + inputs.getCmdOption(CMD_CEX_FILE));

      // Fake call with FALSE SPEC
      if (!isMortyLiveMode()) {
         inputs.addNote("Running FALSE SPEC for debugging.");
         const std::string main_dir{ generated_dir + "/main.smv" };
         const std::string original_main{ StaticHelper::readFile(main_dir) };
         StaticHelper::processFile(main_dir, [](std::string& content) { return StaticHelper::replaceAll(content, std::string("SPEC "), std::string("SPEC FALSE & ")); });
         inputs.addNote("RUNNING NUXMV with command '" + command_nuxmv + "'.");
         std::string result_fake{ StaticHelper::execWithSuccessCode(command_nuxmv, success_code_nuxmv, nullptr) };
         StaticHelper::writeTextToFile(result_fake, generated_dir + "debug_trace_array_FALSE.txt");
         StaticHelper::processFile(main_dir, [](std::string& content) { return StaticHelper::replaceAll(content, std::string("SPEC FALSE & "), std::string("SPEC ")); });
         if (original_main != StaticHelper::readFile(main_dir)) {
            inputs.addError("Main template file was not properly restored after FALSE SPEC test.");
         }
      }
      // EO Fake call with FALSE SPEC

      success = success && (success_code_kratos == EXIT_SUCCESS) && (success_code_nuxmv == EXIT_SUCCESS);
   }

   if (success && inputs.getCmdMultiOption(CMD_MODE).count(MODE_CEX)) // *** Explainability toolchain ***
   {
      inputs.addNote("Executing explainability toolchain on '" + inputs.getCmdOption(CMD_CEX_FILE) + "' in '" + generated_dir + "'.");
      success = success && mc::trajectory_generator::VisualizationLaunchers::quickGenerateGIFs(
         { 0 }, // TODO: For now only first CEX if several given.
         generated_dir,
         StaticHelper::removeLastFileExtension(inputs.getCmdOption(CMD_CEX_FILE)),
         "", // Use default scaling file location.
         mc::trajectory_generator::CexType(mc::trajectory_generator::CexTypeEnum::smv), // TODO: Make this parametrizable
         mc::ALL_TESTCASE_MODES);
   }

   return success && !inputs.hasErrorOccurred()
      ? EXIT_SUCCESS
      : EXIT_FAILURE;
}

// The calls in the strings of this function can be directly used to run the respective functionality 
// from terminal on win or linux (from bin folder), here the calls are wrapped for convenience.
void vfm::test::convenienceArtifactRunHardcoded(
   const MCExecutionType exec,
   const std::string& target_directory,
   const std::string& json_config_path,
   const std::string& env_model_template_path,
   const std::string& vfm_includes_file_path,
   const std::string& cache_dir,
   const std::string& path_to_external_folder,
   const std::string& root_dir,
   const std::string& cex_file_name)
{
   std::vector<std::string> executions{};
   
   // TODO: The cex_file_name comes in env-model-json-file and should be read from there.

#ifdef _WIN32
   if (exec == MCExecutionType::all || exec == MCExecutionType::parser_and_mc || exec == MCExecutionType::parser) {
      executions.push_back("./vfm.exe --mode parser --env-model-json-file " + json_config_path + " --env-model-template-file " + env_model_template_path + " --planner-include-file " + vfm_includes_file_path + " --targetdir " + target_directory + "/" + " --rootdir " + root_dir + " --chache-dir " + cache_dir + " " + CMD_CEX_FILE + " " + cex_file_name);
   }

   if (exec == MCExecutionType::all || exec == MCExecutionType::parser_and_mc || exec == MCExecutionType::mc_and_cex || exec == MCExecutionType::mc) {
      executions.push_back("./vfm.exe --mode mc --targetdir " + target_directory + " --rootdir " + root_dir + " --path-to-kratos " + path_to_external_folder + "/win32/kratos.exe --path-to-cpp " + path_to_external_folder + "/win32/cpp.exe --path-to-nuxmv " + path_to_external_folder + "/win32/nuXmv.exe" + " " + CMD_CEX_FILE + " " + cex_file_name);
   }

   if (exec == MCExecutionType::all || exec == MCExecutionType::mc_and_cex || exec == MCExecutionType::cex) {
      executions.push_back("./vfm.exe --mode cex --targetdir " + target_directory + " --rootdir " + root_dir + " " + CMD_CEX_FILE + " " + cex_file_name);
   }
#elif __linux__ 
   if (exec == MCExecutionType::all || exec == MCExecutionType::parser_and_mc || exec == MCExecutionType::parser) {
      executions.push_back("./vfm --mode parser --env-model-json-file " + json_config_path + " --env-model-template-file " + env_model_template_path + " --planner-include-file " + vfm_includes_file_path + " --targetdir " + target_directory + "/" + " --rootdir " + root_dir + " --chache-dir " + cache_dir + " " + CMD_CEX_FILE + " " + cex_file_name);
   }

   if (exec == MCExecutionType::all || exec == MCExecutionType::parser_and_mc || exec == MCExecutionType::mc_and_cex || exec == MCExecutionType::mc) {
      executions.push_back("./vfm --mode mc --targetdir " + target_directory + " --rootdir " + root_dir + " --path-to-kratos " + path_to_external_folder + "/linux64/kratos --path-to-nuxmv " + path_to_external_folder + "/linux64/nuXmv" + " " + CMD_CEX_FILE + " " + cex_file_name);
   }

   if (exec == MCExecutionType::all || exec == MCExecutionType::mc_and_cex || exec == MCExecutionType::cex) {
      executions.push_back("./vfm --mode cex --targetdir " + target_directory + " --rootdir " + root_dir + " " + CMD_CEX_FILE + " " + cex_file_name);
   }
#endif

   for (const auto& execution : executions) StaticHelper::fakeCallWithCommandLineArguments(execution, artifactRun);
}

void vfm::test::cameraRotationTester()
{
   auto trans{ std::make_shared<Plain3DTranslator>(false) };
   auto perspective{ trans->getPerspective() };
   constexpr float PI{ 3.14159265359 };
   StraightRoadSection lanes{ 3, 3, LANE_WIDTH_M, {} };
   CarPars ego{ 1, 0, 0, RoadGraph::EGO_MOCK_ID, DEFAULT_CAR_DIMENSIONS_M };
   CarParsVec others{ { 2, 100, 100, 0, DEFAULT_CAR_DIMENSIONS_M }, { 0, 150, 150, 1, DEFAULT_CAR_DIMENSIONS_M }, { 1, 130, 130, 2, DEFAULT_CAR_DIMENSIONS_M } };
   lanes.addLaneSegment(LaneSegment(-50, 0, 4));
   lanes.addLaneSegment(LaneSegment(0, 2, 2));
   lanes.addLaneSegment(LaneSegment(50, 0, 4));
   lanes.addLaneSegment(LaneSegment(150, 0, 4));

   // [(x=1.899996, y=0.000000, z=-660.000000), <rot_x=0.000000, rot_y=6.200000, rot_z=1.570796>] <disp_x=0.000000, disp_y=0.000000, disp_z=27.000000>]
   perspective->setCameraX(10);
   perspective->setCameraY(0);
   perspective->setCameraZ(-30);
   perspective->setCameraRotationX(0.3);
   perspective->setCameraRotationY(0);
   perspective->setCameraRotationZ(PI / 2.0);
   perspective->setDisplayWindowX(0);
   perspective->setDisplayWindowY(-8);
   perspective->setDisplayWindowZ(15);
   float one{ 1 };

   for (float i = 0; i > -300; i += 1) {
      HighwayImage img_new{ 1000, 1000, trans, 3 };
      img_new.startOrKeepUpPDF();
      lanes.setEgo(std::make_shared<CarPars>(ego.car_lane_, ego.car_rel_pos_, ego.car_velocity_, RoadGraph::EGO_MOCK_ID, DEFAULT_CAR_DIMENSIONS_M));
      lanes.setOthers(others);
      lanes.setFuturePositionsOfOthers({});

      img_new.paintStraightRoadScene(lanes, true);
      img_new.store("test_new.png");
      img_new.store("test_new.pdf", OutputType::pdf);

      std::string line;
      std::getline(std::cin, line);
      bool plus{ line[0] != '-' };
      std::string item{ plus ? line : line.substr(1) };

      if (item == "M") one *= 10;
      else if (item == "m") one *= 0.1;
      else if (item == "x")  perspective->setCameraX(perspective->getCameraX() + (plus ? one : -one));
      else if (item == "y")  perspective->setCameraY(perspective->getCameraY() + (plus ? one : -one));
      else if (item == "z")  perspective->setCameraZ(perspective->getCameraZ() + (plus ? one : -one));
      else if (item == "cx") perspective->setCameraRotationX(perspective->getRotationCameraX() + (plus ? one : -one));
      else if (item == "cy") perspective->setCameraRotationY(perspective->getRotationCameraY() + (plus ? one : -one));
      else if (item == "cz") perspective->setCameraRotationZ(perspective->getRotationCameraZ() + (plus ? one : -one));
      else if (item == "dx") perspective->setDisplayWindowX(perspective->getDisplayWindowX() + (plus ? one : -one));
      else if (item == "dy") perspective->setDisplayWindowY(perspective->getDisplayWindowY() + (plus ? one : -one));
      else if (item == "dz") perspective->setDisplayWindowZ(perspective->getDisplayWindowZ() + (plus ? one : -one));

      std::cout << perspective->serialize() << std::endl;
      std::cout << one << std::endl;

      std::this_thread::sleep_for(std::chrono::milliseconds(50));
   }
}

void vfm::test::extractInitValuesAca4_1()
{
   const std::string path = "../src/examples/aca4/prm/internal/";
   std::set<std::string> files{
      "Acu",
      "Asm",
      "BaseLci",
      "Drc",
      "Fct",
      "Fip",
      "Fsm",
      "Hmi",
      "Lci",
      "Mon",
      "Sim",
      "Spp" };

   auto inits_str = StaticHelper::split(StaticHelper::readFile(path + "init_values.txt"), "\n");
   std::map<std::string, std::string> inits{};

   for (const auto& str : inits_str) {
      if (!str.empty()) {
         auto pair = StaticHelper::split(str, "=");
         inits.insert({ pair[0], pair[1] });
      }
   }

   for (const auto& file : files) {
      auto file_content = StaticHelper::readFile(path + "prm_fctcf_cal_" + file + "_data.hpp");
      std::string new_content{};

      for (const auto& line : StaticHelper::split(file_content, "\n")) {
         size_t index = line.find(" PRM_");

         if (index == std::string::npos) {
            auto vec = StaticHelper::split(line, " ");
            std::string to_find{ "PRM_fctcf_CAL_" + file + "_" + StaticHelper::replaceAll(StaticHelper::replaceAll(vec.at(vec.size() - 1), ";", ""), "m_", "") + "_INIT_VAR_defaults" };

            if (inits.count(to_find)) {
               std::string value = inits.at(to_find);
               new_content += StaticHelper::replaceAll(line, ";", "") + " = " + value + ";\n";
            }
            else {
               new_content += line + "\n";
            }
         }
         else {
            std::string new_line{ line.substr(0, index) };
            auto vec = StaticHelper::split(new_line, " ");
            std::string to_find{ "PRM_fctcf_CAL_" + file + "_" + StaticHelper::replaceAll(vec.at(vec.size() - 1), "m_", "") + "_INIT_VAR_defaults" };

            if (inits.count(to_find)) {
               std::string value = inits.at(to_find);
               new_content += new_line + " = " + value + ";\n";
            }
            else {
               Failable::getSingleton()->addWarning("'" + to_find + "' not found.");
               new_content += line + "\n";
            }
         }
      }

      StaticHelper::writeTextToFile(new_content, path + "prm_fctcf_cal_" + file + "_data.hpp");
   }

   termnate();
}

void vfm::test::aca4_1Run()
{
   StaticHelper::removeAllFilesSafe(std::filesystem::path("./tmp"), false);
   //convenienceArtifactRunHardcoded(
   //   MCExecutionType::parser, 
   //   "../src/examples/aca4/generated",
   //   "../src/examples/aca4/envmodel_config.json",
   //   "../src/templates/EnvModel.tpl",
   //   "../src/examples/aca4/vfm-includes.txt");
   //std::cin.get();
   convenienceArtifactRunHardcoded(
      MCExecutionType::mc,
      "../src/examples/aca4/generated_config_aca",
      "../src/examples/aca4/envmodel_config.json",
      "../src/templates/EnvModel.tpl",
      "../src/examples/aca4/vfm-includes.txt");
   termnate();
}

static const Vec2D dim3D{ 500, 120 };

std::shared_ptr<RoadGraph> vfm::test::paintExampleRoadGraphCrossing(
   const bool write_to_files, 
   const std::shared_ptr<RoadGraph> ego_section)
{
   assert(!ego_section || ego_section->isRootedInZeroAndUnturned());
   assert(!ego_section || ego_section->getAllNodes().size() == 1);
   assert(!ego_section || ego_section->getMyRoad().getEgo());

   // Strange junction
   std::shared_ptr<HighwayTranslator> trans2{ std::make_shared<Plain2DTranslator>() };
   std::shared_ptr<HighwayTranslator> trans3{ std::make_shared<Plain3DTranslator>(false) };
   HighwayImage image2{ 3000, 2000, trans2, 4 };
   HighwayImage image3{ 1500, 500, trans3, 4 };
   image2.restartPDF();
   image3.restartPDF();
   LaneSegment segment11{ 0, 0, 6 };
   LaneSegment segment12{ 20, 2, 4 };
   LaneSegment segment21{ 0, 2, 4 };
   LaneSegment segment22{ 30, 0, 6 };
   LaneSegment segment31{ 0, 2, 4 };
   LaneSegment segment32{ 25, 0, 6 };
   LaneSegment segment41{ 0, 0, 6 };
   LaneSegment segment42{ 35, 2, 4 };
   StraightRoadSection sectiona1{ 4, 4, 50, LANE_WIDTH_M };
   StraightRoadSection sectiona2{ 4, 4, 60, LANE_WIDTH_M };
   StraightRoadSection sectiona3{ 4, 4, 100, LANE_WIDTH_M };
   StraightRoadSection sectiona4{ 4, 4, 55, LANE_WIDTH_M };
   sectiona1.addLaneSegment(segment11);
   sectiona1.addLaneSegment(segment12);
   sectiona2.addLaneSegment(segment21);
   sectiona2.addLaneSegment(segment22);
   sectiona3.addLaneSegment(segment31);
   sectiona3.addLaneSegment(segment32);
   sectiona4.addLaneSegment(segment41);
   sectiona4.addLaneSegment(segment42);
   std::shared_ptr<CarPars> egoa = std::make_shared<CarPars>(20, 40, 13, RoadGraph::EGO_MOCK_ID, DEFAULT_CAR_DIMENSIONS_M);
   std::map<int, std::pair<float, float>> future_positions_of_others1{};
   std::map<int, std::pair<float, float>> future_positions_of_others2{};
   std::map<int, std::pair<float, float>> future_positions_of_others3{};
   std::map<int, std::pair<float, float>> future_positions_of_others4{};
   CarParsVec othersa1{ };
   CarParsVec othersa2{ };
   CarParsVec othersa3{ };
   CarParsVec othersa4{ };
   sectiona1.setEgo(egoa);
   sectiona1.setOthers(othersa1);
   sectiona1.setFuturePositionsOfOthers(future_positions_of_others1);
   sectiona2.setEgo(nullptr);
   sectiona2.setOthers(othersa2);
   sectiona2.setFuturePositionsOfOthers(future_positions_of_others2);
   sectiona3.setEgo(nullptr);
   sectiona3.setOthers(othersa3);
   sectiona3.setFuturePositionsOfOthers(future_positions_of_others3);
   sectiona4.setEgo(nullptr);
   sectiona4.setOthers(othersa4);
   sectiona4.setFuturePositionsOfOthers(future_positions_of_others4);

   auto ra1 = std::make_shared<RoadGraph>(1);
   auto ra2 = std::make_shared<RoadGraph>(2);
   auto ra3 = std::make_shared<RoadGraph>(3);
   auto ra4 = std::make_shared<RoadGraph>(4);
   ra1->setMyRoad(sectiona1);

   if (ego_section) {
      ego_section->getMyRoad().setSectionEnd(ra1->getMyRoad().getLength());
      ra1 = ego_section;
   }

   ra1->setOriginPoint({ 0, 6 });
   ra1->setAngle(0);
   ra2->setMyRoad(sectiona2);
   ra2->setOriginPoint({ 60, 5 * vfm::LANE_WIDTH_M });
   ra2->setAngle(3.1415 / 2);
   ra3->setMyRoad(sectiona3);
   ra3->setOriginPoint({ ra1->getMyRoad().getLength() + 25, 6 });
   ra3->setAngle(0);
   ra4->setMyRoad(sectiona4);
   ra4->setOriginPoint({ 60, -ra4->getMyRoad().getLength() - 10 });
   ra4->setAngle(3.1415 / 2);
   ra1->addSuccessor(ra2);
   ra1->addSuccessor(ra3);
   ra4->addSuccessor(ra2);
   ra4->addSuccessor(ra3);

   if (write_to_files) {
      bool old2 = image2.PAINT_ROUNDABOUT_AROUND_EGO_SECTION_FOR_TESTING_;
      bool old3 = image3.PAINT_ROUNDABOUT_AROUND_EGO_SECTION_FOR_TESTING_;
      image2.PAINT_ROUNDABOUT_AROUND_EGO_SECTION_FOR_TESTING_ = false;
      image3.PAINT_ROUNDABOUT_AROUND_EGO_SECTION_FOR_TESTING_ = false;

      image2.fillImg(BROWN);
      image3.paintEarthAndSky(true);
      image2.paintRoadGraph(ra1, { 500, 60 }, HighwayImage::PlainRoadMode::regular, {}, true, 50, 70);
      image2.store("../examples/crossing", OutputType::pdf);
      image2.store("../examples/crossing", OutputType::png);
      image3.paintRoadGraph(ra1, dim3D, HighwayImage::PlainRoadMode::regular);
      image3.store("../examples/crossing_3d", OutputType::pdf);
      image3.store("../examples/crossing_3d", OutputType::png);

      image2.PAINT_ROUNDABOUT_AROUND_EGO_SECTION_FOR_TESTING_ = old2;
      image3.PAINT_ROUNDABOUT_AROUND_EGO_SECTION_FOR_TESTING_ = old3;
   }

   return ra1;
}

std::shared_ptr<RoadGraph> vfm::test::paintExampleRoadGraphStrangeJunction(
   const bool write_to_files, 
   const std::shared_ptr<RoadGraph> ego_section)
{
   assert(!ego_section || ego_section->isRootedInZeroAndUnturned());
   assert(!ego_section || ego_section->getAllNodes().size() == 1);
   assert(!ego_section || ego_section->getMyRoad().getEgo());

   // Strange junction
   std::shared_ptr<HighwayTranslator> trans2{ std::make_shared<Plain2DTranslator>() };
   std::shared_ptr<HighwayTranslator> trans3{ std::make_shared<Plain3DTranslator>(false) };
   HighwayImage image2{ 3000, 2000, trans2, 4 };
   HighwayImage image3{ 1500, 500, trans3, 4 };
   image2.restartPDF();
   image2.fillImg(BLACK);
   image3.restartPDF();
   image3.fillImg(BLACK);
   //image3.paintEarthAndSky({ 1500, 500 });
   LaneSegment segment11{ 0, 2, 6 };
   LaneSegment segment12{ 20, 0, 6 };
   LaneSegment segment21{ 0, 0, 4 };
   LaneSegment segment22{ 30, 2, 6 };
   LaneSegment segment31{ 0, 2, 6 };
   LaneSegment segment32{ 25, 0, 4 };
   LaneSegment segment41{ 0, 2, 6 };
   LaneSegment segment42{ 35, 0, 4 };
   StraightRoadSection sectiona1{ 4, 4, 50, LANE_WIDTH_M };
   StraightRoadSection sectiona2{ 4, 4, 60, LANE_WIDTH_M };
   StraightRoadSection sectiona3{ 4, 4, 100, LANE_WIDTH_M };
   StraightRoadSection sectiona4{ 4, 4, 55, LANE_WIDTH_M };
   sectiona1.addLaneSegment(segment11);
   sectiona1.addLaneSegment(segment12);
   sectiona2.addLaneSegment(segment21);
   sectiona2.addLaneSegment(segment22);
   sectiona3.addLaneSegment(segment31);
   sectiona3.addLaneSegment(segment32);
   sectiona4.addLaneSegment(segment41);
   sectiona4.addLaneSegment(segment42);
   std::shared_ptr<CarPars> egoa = std::make_shared<CarPars>(2, 40, 13, RoadGraph::EGO_MOCK_ID, DEFAULT_CAR_DIMENSIONS_M);
   std::map<int, std::pair<float, float>> future_positions_of_others1{};
   std::map<int, std::pair<float, float>> future_positions_of_others2{};
   std::map<int, std::pair<float, float>> future_positions_of_others3{};
   std::map<int, std::pair<float, float>> future_positions_of_others4{};
   CarParsVec othersa1{ { 1, -20, 1, 0, DEFAULT_CAR_DIMENSIONS_M }, { 2, -50, 11, 1, DEFAULT_CAR_DIMENSIONS_M } };
   CarParsVec othersa2{ { 2, 4, 3, 2, DEFAULT_CAR_DIMENSIONS_M }, { 1, 22, 11, 3, DEFAULT_CAR_DIMENSIONS_M } };
   CarParsVec othersa3{ { 2, 40, 3, 4, DEFAULT_CAR_DIMENSIONS_M }, { 1, 22, 11, 5, DEFAULT_CAR_DIMENSIONS_M } };
   CarParsVec othersa4{ { 1, 50, 3, 6, DEFAULT_CAR_DIMENSIONS_M }, { 1, 22, 11, 6, DEFAULT_CAR_DIMENSIONS_M } };
   sectiona1.setEgo(egoa);
   sectiona1.setOthers(othersa1);
   sectiona1.setFuturePositionsOfOthers(future_positions_of_others1);
   sectiona2.setEgo(nullptr);
   sectiona2.setOthers(othersa2);
   sectiona2.setFuturePositionsOfOthers(future_positions_of_others2);
   sectiona3.setEgo(nullptr);
   sectiona3.setOthers(othersa3);
   sectiona3.setFuturePositionsOfOthers(future_positions_of_others3);
   sectiona4.setEgo(nullptr);
   sectiona4.setOthers(othersa4);
   sectiona4.setFuturePositionsOfOthers(future_positions_of_others4);

   auto ra1 = std::make_shared<RoadGraph>(1);
   auto ra2 = std::make_shared<RoadGraph>(2);
   auto ra3 = std::make_shared<RoadGraph>(3);
   auto ra4 = std::make_shared<RoadGraph>(4);
   ra1->setMyRoad(sectiona1);

   if (ego_section) {
      ego_section->getMyRoad().setSectionEnd(ra1->getMyRoad().getLength());
      ra1 = ego_section;
   }

   ra1->setOriginPoint({ 0, 6 });
   ra1->setAngle(0);
   ra2->setMyRoad(sectiona2);
   ra2->setOriginPoint({ 75, 5 * vfm::LANE_WIDTH_M });
   ra2->setAngle(3.1415 / 2.1);
   ra3->setMyRoad(sectiona3);
   ra3->setOriginPoint({ ra3->getMyRoad().getLength() + 85 + vfm::LANE_WIDTH_M, 6 });
   ra3->setAngle(-3.1415);
   ra4->setMyRoad(sectiona4);
   ra4->setOriginPoint({ 65, -2.5 * vfm::LANE_WIDTH_M });
   ra4->setAngle(-3.1415 / 1.9);
   ra1->addSuccessor(ra2);
   ra3->addSuccessor(ra2);
   ra1->addSuccessor(ra4);
   ra3->addSuccessor(ra4);

   if (write_to_files) {
      bool old2 = image2.PAINT_ROUNDABOUT_AROUND_EGO_SECTION_FOR_TESTING_;
      bool old3 = image3.PAINT_ROUNDABOUT_AROUND_EGO_SECTION_FOR_TESTING_;
      image2.PAINT_ROUNDABOUT_AROUND_EGO_SECTION_FOR_TESTING_ = false;
      image3.PAINT_ROUNDABOUT_AROUND_EGO_SECTION_FOR_TESTING_ = false;

      image2.fillImg(BROWN);
      image3.paintEarthAndSky(true);
      image2.paintRoadGraph(ra1, { 500, 60 }, HighwayImage::PlainRoadMode::regular, {}, true);
      image2.store("../examples/junction", OutputType::pdf);
      image2.store("../examples/junction", OutputType::png);
      image3.paintRoadGraph(ra1, dim3D, HighwayImage::PlainRoadMode::regular);
      image3.store("../examples/junction_3d", OutputType::pdf);
      image3.store("../examples/junction_3d", OutputType::png);

      image2.PAINT_ROUNDABOUT_AROUND_EGO_SECTION_FOR_TESTING_ = old2;
      image3.PAINT_ROUNDABOUT_AROUND_EGO_SECTION_FOR_TESTING_ = old3;
   }

   return ra1;
}

std::shared_ptr<RoadGraph> vfm::test::paintExampleRoadGraphRoundabout(const bool write_to_files, const std::shared_ptr<RoadGraph> ego_section)
{
   assert(!ego_section || ego_section->isRootedInZeroAndUnturned());
   assert(!ego_section || ego_section->getAllNodes().size() == 1);
   assert(!ego_section || ego_section->getMyRoad().getEgo());

   // Roundabout
   std::shared_ptr<HighwayTranslator> trans2{ std::make_shared<Plain2DTranslator>() };
   std::shared_ptr<HighwayTranslator> trans3{ std::make_shared<Plain3DTranslator>(false) };
   HighwayImage image2{ 3000, 2000, trans2, 4 };
   HighwayImage image3{ 1500, 500, trans3, 4 };
   image2.restartPDF();
   image2.fillImg(BLACK);
   image3.restartPDF();
   image3.fillImg(BLACK);
   //image3.paintEarthAndSky({ 1500, 500 });

   static constexpr int lanes0{ 3 };
   static constexpr int lanes1{ 3 };
   static constexpr int lanes2{ 3 };
   static constexpr int lanes3{ 3 };
   static constexpr int lanes4{ 3 };
   static constexpr int lanes5{ 3 };
   static constexpr int lanes6{ 3 };
   static constexpr int lanes7{ 3 };

   LaneSegment segment0{ 0, 0, (lanes0 - 1) * 2 };
   LaneSegment segment1{ 0, 0, (lanes1 - 1) * 2 };
   LaneSegment segment2{ 0, 0, (lanes2 - 1) * 2 };
   LaneSegment segment3{ 0, 0, (lanes3 - 1) * 2 };
   LaneSegment segment4{ 0, 0, (lanes4 - 1) * 2 };
   LaneSegment segment5{ 0, 0, (lanes5 - 1) * 2 };
   LaneSegment segment6{ 0, 0, (lanes6 - 1) * 2 };
   LaneSegment segment7{ 0, 0, (lanes7 - 1) * 2 };
   StraightRoadSection section0{ lanes0, lanes0, 50, LANE_WIDTH_M };
   StraightRoadSection section1{ lanes1, lanes1, 50, LANE_WIDTH_M };
   StraightRoadSection section2{ lanes2, lanes2, 50, LANE_WIDTH_M };
   StraightRoadSection section3{ lanes3, lanes3, 50, LANE_WIDTH_M };
   StraightRoadSection section4{ lanes4, lanes4, 50, LANE_WIDTH_M };
   StraightRoadSection section5{ lanes5, lanes5, 50, LANE_WIDTH_M };
   StraightRoadSection section6{ lanes6, lanes6, 50, LANE_WIDTH_M };
   StraightRoadSection section7{ lanes7, lanes7, 50, LANE_WIDTH_M };
   section0.addLaneSegment(segment0);
   section1.addLaneSegment(segment1);
   section2.addLaneSegment(segment2);
   section3.addLaneSegment(segment3);
   section4.addLaneSegment(segment4);
   section5.addLaneSegment(segment5);
   section6.addLaneSegment(segment6);
   section7.addLaneSegment(segment7);
   std::shared_ptr<CarPars> ego = std::make_shared<CarPars>(2, 0, 0, RoadGraph::EGO_MOCK_ID, DEFAULT_CAR_DIMENSIONS_M);
   std::map<int, std::pair<float, float>> future_positions_of_others{};
   CarParsVec others0{ { 0, 10, 0, 0, DEFAULT_CAR_DIMENSIONS_M } };
   CarParsVec others1{ { 0, 40, 0, 1, DEFAULT_CAR_DIMENSIONS_M } };
   CarParsVec others2{};
   CarParsVec others3{};
   CarParsVec others4{};
   CarParsVec others5{};
   CarParsVec others6{};
   CarParsVec others7{};
   section0.setEgo(ego);
   section0.setOthers(others0);
   section0.setFuturePositionsOfOthers(future_positions_of_others);
   section1.setEgo(nullptr);
   section1.setOthers(others1);
   section1.setFuturePositionsOfOthers(future_positions_of_others);
   section2.setEgo(nullptr);
   section2.setOthers(others2);
   section2.setFuturePositionsOfOthers(future_positions_of_others);
   section3.setEgo(nullptr);
   section3.setOthers(others3);
   section3.setFuturePositionsOfOthers(future_positions_of_others);
   section4.setEgo(nullptr);
   section4.setOthers(others4);
   section4.setFuturePositionsOfOthers(future_positions_of_others);
   section5.setEgo(nullptr);
   section5.setOthers(others5);
   section5.setFuturePositionsOfOthers(future_positions_of_others);
   section6.setEgo(nullptr);
   section6.setOthers(others6);
   section6.setFuturePositionsOfOthers(future_positions_of_others);
   section7.setEgo(nullptr);
   section7.setOthers(others7);
   section7.setFuturePositionsOfOthers(future_positions_of_others);

   auto r0 = std::make_shared<RoadGraph>(0);
   auto r1 = std::make_shared<RoadGraph>(1);
   auto r2 = std::make_shared<RoadGraph>(2);
   auto r3 = std::make_shared<RoadGraph>(3);
   auto r4 = std::make_shared<RoadGraph>(4);
   auto r5 = std::make_shared<RoadGraph>(5);
   auto r6 = std::make_shared<RoadGraph>(6);
   auto r7 = std::make_shared<RoadGraph>(7);

   if (ego_section) {
      ego_section->my_road_.section_end_ = section0.getLength();
      r0 = ego_section;
   }
   else {
      r0->setMyRoad(section0);
   }

   r1->setMyRoad(section1);
   r2->setMyRoad(section2);
   r3->setMyRoad(section3);
   r4->setMyRoad(section4);
   r5->setMyRoad(section5);
   r6->setMyRoad(section6);
   r7->setMyRoad(section7);
   constexpr float rad{ 60.0f };
   const Vec2D mid{ 25, rad };
   Vec2D p0{ 0, 0 };
   Vec2D p1{ 0, 0 };
   Vec2D p2{ 0, 0 };
   Vec2D p3{ 0, 0 };
   Vec2D p4{ 0, 0 };
   Vec2D p5{ 0, 0 };
   const float a0{ 0 };
   const float a1{ 3.1415 / 3 };
   const float a2{ 2 * 3.1415 / 3 };
   const float a3{ 3.1415 };
   const float a4{ 4 * 3.1415 / 3 };
   const float a5{ 5 * 3.1415 / 3 };
   p1.rotate(a1, mid);
   p2.rotate(a2, mid);
   p3.rotate(a3, mid);
   p4.rotate(a4, mid);
   p5.rotate(a5, mid);

   r0->setOriginPoint(p0);
   r0->setAngle(a0);
   r1->setOriginPoint(p1);
   r1->setAngle(a1);
   r2->setOriginPoint(p2);
   r2->setAngle(a2);
   r3->setOriginPoint(p3);
   r3->setAngle(a3);
   r4->setOriginPoint(p4);
   r4->setAngle(a4);
   r5->setOriginPoint(p5);
   r5->setAngle(a5);

   r6->setOriginPoint({ 120, 12.5 * 3.75 });
   r6->setAngle(0);
   r7->setOriginPoint({ 170, 19 * 3.75 });
   r7->setAngle(-3.1415);
   r0->addSuccessor(r1);
   r1->addSuccessor(r2);
   r2->addSuccessor(r3);
   r3->addSuccessor(r4);
   r4->addSuccessor(r5);
   r5->addSuccessor(r0);
   r7->addSuccessor(r2);
   r1->addSuccessor(r6);

   if (write_to_files) {
      bool old2 = image2.PAINT_ROUNDABOUT_AROUND_EGO_SECTION_FOR_TESTING_;
      bool old3 = image3.PAINT_ROUNDABOUT_AROUND_EGO_SECTION_FOR_TESTING_;
      image2.PAINT_ROUNDABOUT_AROUND_EGO_SECTION_FOR_TESTING_ = false;
      image3.PAINT_ROUNDABOUT_AROUND_EGO_SECTION_FOR_TESTING_ = false;

      image2.fillImg(BROWN);
      image3.paintEarthAndSky(true);
      image2.paintRoadGraph(r1, { 500, 60 }, HighwayImage::PlainRoadMode::regular, {}, true, 60, (float)r0->getMyRoad().getNumActualLanes() / 2.0f);
      image2.store("../examples/roundabout", OutputType::pdf);
      image2.store("../examples/roundabout", OutputType::png);
      image3.paintRoadGraph(r1, dim3D, HighwayImage::PlainRoadMode::regular, {}, true, 0, 0);
      image3.store("../examples/roundabout_3d", OutputType::pdf);
      image3.store("../examples/roundabout_3d", OutputType::png);

      image2.PAINT_ROUNDABOUT_AROUND_EGO_SECTION_FOR_TESTING_ = old2;
      image3.PAINT_ROUNDABOUT_AROUND_EGO_SECTION_FOR_TESTING_ = old3;
   }

   return r0;
}

// --- Remaining comments from main.cpp ---

   //   std::string program = R"(
   //@a = 4;
   //if (c == 0) {
   //   @c = 1;
   //   @b = (b + 1) % 15;
   //} else if (c == 1) {
   //   @c = 2;
   //   @b = max(b - 1, 0);
   //} else {
   //   @c = 0;
   //};
   //@b = (b * 2) % 15;
   //if (b == 2 || e > 3 || e < f) {
   //   @b = c * b % 15;
   //};
   //@d = c * b;
   //)";
   //
   //   program = StaticHelper::removeComments(program);
   //   StaticHelper::preprocessCppConvertAllSwitchsToIfs(program);
   //   StaticHelper::preprocessCppConvertElseIfToPlainElse(program);
   //   const auto formula = MathStruct::parseMathStruct(program)->toTermIfApplicable();
   //   auto env_model_dummy = std::make_shared<mc::TypeAbstractionLayer>();
   //   //env_model_dummy->addVariableWithEnumType("f_state.m_state", { "StateMachineState::k_init", "StateMachineState::k_passive", "StateMachineState::k_active" }, "StateMachineState::k_init");
   //   //env_model_dummy->addIntegerVariable("f_state.m_state_machine_resume_speed", 0, 1000, "0");
   //   //env_model_dummy->addIntegerVariable("f_state.m_state_machine_set_speed", 0, 1000, "0");
   //   //env_model_dummy->addIntegerVariable("f_state.m_time_gap_leveh___609___.v", -1000, 1000, "0");
   //   FSMs::testCreationFromFormula(100, formula, 0, 5, 15, 256, 256, 0.01, env_model_dummy, nullptr, true, false, FSMCreationFromFormulaType::quick_translation_to_independent_lines);
   //
   //   for (int i = 0;; i++) {
   //      std::cout << i << ")" << std::endl;
   //      if (!FSMs::testCreationFromFormula(100, nullptr, i, 15, 7, 256, 256, 0.01, nullptr, nullptr, false, false, FSMCreationFromFormulaType::quick_translation_to_independent_lines)) {
   //         std::cout << "FAILED";
   //         std::cin.get();
   //      }
   //   }
   //
   //   termnate();

   // TODO: This fails.
   //std::string fmla_str = "0 || (0 == 116 % 24 + ((id(156 % 117) <= min((0 > (11 || 206)), (147 >= 164) - 64 % 212)) <= rsqrt(55)))";
   //auto fmla = MathStruct::parseMathStruct(fmla_str);
   //MathStruct::testJitVsNojit(fmla);

   //termnate();

   //auto data = std::make_shared<DataPack>();
   //data->addArrayAndOrSetArrayVal(".A", 500, 4);
   //data->addArrayAndOrSetArrayVal(".H_f", 400, 3.4);
   //data->addOrSetSingleVal("a", 6);
   //data->setHeapLocation(10, 3.1234);

   //// This only fails for a 64-Bit-Release build on Windows (VS). Works fine für 32-Bit, Debug and on OSD.
   //MathStruct::testJitVsNojit("--(.A(45))", data, true);
   //termnate();


   //std::string path = "../examples/mc/yaaa/aca5/";
   //auto res = vfm::yaaaModelCheckerWrapper((path + "InlaneDriving.activity_graph.json").c_str(), path.c_str(), true);
   //std::cout << res << std::endl;
   //vfm::freeModelCheckerReturnValue();
   //termnate();

   //   const std::string grammar_str = R"(Rule-separator-symbol: $<block>
   //Inner-separator-symbol: '<block>
   //Transition-symbol: :=><block>
   //Nondeterminism-symbol: :|<block>
   //Pseudo-epsilon-symbol: <><block>
   //Start-symbol: ~<block>
   //Terminals: '!'(')'*'+','x'{'}'<block>
   //Non-terminals: '~'~1'~2'<block>
   //Production-rules:
   //~ :=> '~'+'~1' :| '~1'$
   //~1 :=> '~1'*'~2' :| '~2'$
   //~2 :=> '!'('~')' :| '('~')' :| '*'('~','~')' :| '+'('~','~')' :| 'x'$
   //<block>)";
   //
   //   auto grammar = std::make_shared<earley::Grammar>();
   //   grammar->parseProgram(grammar_str, nullptr);
   //
   //   MathStruct::testEarleyParsing({ { "+", "*", "!" } }, MathStruct::EarleyChoice::Parser, "!(x) + x * x", 0, 2, false, grammar, nullptr, nullptr, true, true);
   //
   //   termnate();

// --- EO remaining comments from main.cpp ---

vfm::test::MCVehicleState vfm::test::convertHEToMC(const HEObservation& observed, const std::optional<MCVehicleState>& planned, const HEToMCConversion& conversion)
{
   static constexpr float LANE_WIDTH{ 4.0f };
   const int technical_lanes{ conversion.num_technical_lanes };
   const float road_width{ conversion.num_lanes * LANE_WIDTH };

   // Technical lane p = (2*T - 1) - 2*T*(y_adj + W/2) / (A*W) with T technical lanes, A lanes, lane width W.
   const float y_adj{ observed.lat_pos - observed.lat_vel * conversion.head_const };
   float abs_pos{ observed.long_pos * conversion.dist_scale };
   float v{ observed.long_vel * conversion.vel_scale };
   float on_lane{ (2.0f * technical_lanes - 1.0f) - 2.0f * technical_lanes * (y_adj + LANE_WIDTH / 2.0f) / road_width };

   // Shift before snapping: snapped values would hide sub-grid deviations and need rounding twice.
   if (planned) {
      const auto shift = [](const float value, const float target, const float fraction) { return (1.0f - fraction) * value + fraction * target; };
      abs_pos = shift(abs_pos, (float)planned->abs_pos, conversion.long_pos_shift_to_plan);
      v = shift(v, (float)planned->v, conversion.vel_shift_to_plan);
      on_lane = shift(on_lane, (float)planned->on_lane, conversion.lat_pos_shift_to_plan);
   }

   // Truncation biases positions toward zero, so forward cars lag their plan by one unit. Velocities stay
   // truncated: rounding turns residual speeds of parked cars into 1 and contradicts their INVAR v = 0.
   const int max_on_lane{ 2 * (technical_lanes - 1) };
   return {
      conversion.round_inputs ? static_cast<int>(std::lround(abs_pos)) : static_cast<int>(abs_pos),
      static_cast<int>(v),
      (std::max)(0, (std::min)(max_on_lane, (int)std::round(on_lane))) };
}

void vfm::test::prepareInputForMortyUCD(const std::string& input_str, const float head_const, const int num_lanes, const int num_technical_lanes, const std::string& trace_path)
{
   std::optional<mc::McWorkflow> local_workflow{};
   const mc::McWorkflow& workflow{ isMortyLiveMode() ? sharedLiveWorkflow() : local_workflow.emplace() };
   const std::string OUTPUT_BASE_PATH{ workflow.getGeneratedDir("./morty/", "envmodel_config.tpl.json").string() };
   const std::string ucd_config_prios_str{ workflow.getValueForJSONKeyAsString("UCD_CONFIG_PRIOS", "./morty/", "envmodel_config.tpl.json", "#TEMPLATE") };
   const std::vector<std::string> ucd_config_prios_vec{ StaticHelper::split(ucd_config_prios_str, ";") };
   const nlohmann::json template_root = workflow.getTemplateJSON("./morty/envmodel_config.tpl.json");
   const bool task11{ template_root.contains("#TEMPLATE") && template_root["#TEMPLATE"].contains("UCD_EXP_NUM")
      && template_root["#TEMPLATE"]["UCD_EXP_NUM"] == 11 };
   const bool round_inputs{ template_root.contains("#TEMPLATE") && template_root["#TEMPLATE"].contains("UCD_ROUND_INPUTS")
      && template_root["#TEMPLATE"]["UCD_ROUND_INPUTS"].is_boolean() && template_root["#TEMPLATE"]["UCD_ROUND_INPUTS"].get<bool>() };
   const auto shift_to_plan = [&template_root, &workflow](const std::string& key) {
      if (!template_root.contains("#TEMPLATE") || !template_root["#TEMPLATE"].contains(key)) return 0.0f;
      const auto& value{ template_root["#TEMPLATE"][key] };
      if (!value.is_number() || value.get<float>() < 0.0f || value.get<float>() > 1.0f) {
         workflow.addFatalError(key + " must be a number between 0 and 1.");
         return 0.0f;
      }
      return value.get<float>();
   };
   const float long_pos_shift_to_plan{ shift_to_plan("UCD_SHIFT_TO_PLAN_LONG_POS") };
   const float lat_pos_shift_to_plan{ shift_to_plan("UCD_SHIFT_TO_PLAN_LAT_POS") };
   const float vel_shift_to_plan{ shift_to_plan("UCD_SHIFT_TO_PLAN_VEL") };

   // With COMPACT_LOCATION_STATE, a non-ego listed in NONEGO_ALLOWED_SECTIONS has no state on other sections or on
   // connectors leading to or from them, so only its own seclets are candidates (cars without an entry may use all).
   std::map<int, std::set<int>> allowed_sections{};
   if (template_root.contains("#TEMPLATE")) {
      const auto& tpl{ template_root["#TEMPLATE"] };
      const bool compact_location_state{ tpl.contains("COMPACT_LOCATION_STATE") && tpl["COMPACT_LOCATION_STATE"].is_boolean()
         && tpl["COMPACT_LOCATION_STATE"].get<bool>() };
      if (compact_location_state && tpl.contains("NONEGO_ALLOWED_SECTIONS") && tpl["NONEGO_ALLOWED_SECTIONS"].is_string()) {
         static const std::regex entry_regex{ R"(@\(@\((-?[0-9]+)\)@@\(((?:@\(-?[0-9]+\)@)*)\)@\)@)" };
         static const std::regex section_regex{ R"(@\((-?[0-9]+)\)@)" };
         const std::string value{ tpl["NONEGO_ALLOWED_SECTIONS"].get<std::string>() };
         for (std::sregex_iterator it{ value.begin(), value.end(), entry_regex }, end{}; it != end; ++it) {
            auto& sections_of_car{ allowed_sections[std::stoi((*it)[1].str())] };
            const std::string list{ (*it)[2].str() };
            for (std::sregex_iterator s{ list.begin(), list.end(), section_regex }; s != end; ++s) {
               sections_of_car.insert(std::stoi((*s)[1].str()));
            }
         }
      }
   }
   const auto may_use = [&allowed_sections](const int car, const int section) {
      const auto entry{ allowed_sections.find(car) };
      return entry == allowed_sections.end() || entry->second.count(section) > 0;
   };

   auto cars = StaticHelper::split(input_str, ";");
   int null_pos{};

   // Read scaling factors to convert HE real-world values into MC-space units.
   float dist_scale = 1.0f;
   float vel_scale = 1.0f;
   for (const auto& cn : ucd_config_prios_vec) {
      if (cn.empty()) continue;
      const std::string sf{ OUTPUT_BASE_PATH + cn + "/" + TIMESCALING_FILENAME };
      if (std::filesystem::exists(sf)) {
         static std::mutex scale_mutex{};
         static std::map<std::string, std::pair<float, float>> scale_cache{}; // Parsing the description takes ~30 ms.
         const std::string description{ StaticHelper::readFile(sf) };
         std::lock_guard<std::mutex> lock{ scale_mutex };
         auto cached{ scale_cache.find(description) };
         if (cached == scale_cache.end()) {
            ScaleDescription sd{ description };
            const float time_scale{ sd.getTimeScalingFactor() };
            const float distance_scale{ sd.getDistanceScalingFactor() };
            cached = scale_cache.insert({ description, { distance_scale, (time_scale > 0) ? distance_scale / time_scale : 1.0f } }).first;
         }
         dist_scale = cached->second.first;
         vel_scale = cached->second.second;
         break;
      } else {
         Failable::getSingleton()->addError("Scaling factor file " + sf + " does not exist. Using default scaling factors of 1.0.");
      }
   }

   cars.erase(cars.end() - 1);

   // Lane/road geometry constants (same convention as the HE painter and section-0 mapping).
   static constexpr float LANE_WIDTH = 4.0f;
   const float road_width = num_lanes * LANE_WIDTH;
   const float lat_center = LANE_WIDTH * (num_lanes - 1) / 2.0f; // Lateral center of the road (rotation center).
   const HEToMCConversion conversion{ dist_scale, vel_scale, head_const, num_lanes, num_technical_lanes, round_inputs,
      long_pos_shift_to_plan, lat_pos_shift_to_plan, vel_shift_to_plan };

   // Load the (static) section/arc geometry from a debug trace, exactly as extractVehPosFromNusmvFile
   // does for the reverse (painting) direction. Any trace of this scenario contains the geometry.
   struct SectionGeom { int id; float angle_deg; float sx; float sy; float end; };
   std::vector<SectionGeom> sections{};
   std::vector<std::pair<int, int>> connectors{}; // (from_section_id, to_section_id)
   std::map<int, std::tuple<int, int, int>> planned_seclets{}; // car -> (on_straight_section, traversion_from, traversion_to) at step 1 of the last plan
   std::map<int, std::pair<std::tuple<int, int, int>, MCVehicleState>> planned_next_states{}; // car -> (seclet, state) the last plan expects now

   {
      std::string resolved_trace_path{ (trace_path == "AUTO") ? std::string{} : trace_path };
      if (resolved_trace_path.empty()) { // Fall back to the first config with a counterexample (the selected one in "all" mode).
         for (const auto& cn : ucd_config_prios_vec) {
            if (cn.empty()) continue;
            const std::string p{ OUTPUT_BASE_PATH + cn + "/debug_trace_array.txt" };
            if (std::filesystem::exists(p) && !StaticHelper::extractMCTracesFromNusmvFile(
               p, StaticHelper::TraceExtractionMode::quick_only_detect_if_empty).empty()) { resolved_trace_path = p; break; }
         }
      }

      if (!resolved_trace_path.empty() && std::filesystem::exists(resolved_trace_path)) {
         const auto traces = StaticHelper::extractMCTracesFromNusmvFile(resolved_trace_path);
         if (!traces.empty() && !traces[0].empty()) {
            MCTrace trace{ traces[0] };
            trace.setOutputLevels(vfm::ErrorLevelEnum::invalid, vfm::ErrorLevelEnum::invalid); // Quiet; we use errors as "not present".
            static constexpr int NEXT_MC_STEP{ 2 }; // Dummy state trap: trace index 2k is MC step k (see postprocessTrace).

            for (int c = 0; c < (int)cars.size(); ++c) {
               const std::string prefix{ "env.veh___6" + std::to_string(c) + "9___." };
               trace.resetAllErrors();
               const auto sec_str = trace.getLastValueOfVariableAtStep(prefix + "on_straight_section", NEXT_MC_STEP);
               const auto from_str = trace.getLastValueOfVariableAtStep(prefix + "traversion_from", NEXT_MC_STEP);
               const auto to_str = trace.getLastValueOfVariableAtStep(prefix + "traversion_to", NEXT_MC_STEP);
               if (!trace.hasErrorOccurred()) {
                  planned_seclets[c] = { (int)std::stof(sec_str), (int)std::stof(from_str), (int)std::stof(to_str) };
               }

               if (trace.size() > NEXT_MC_STEP) {
                  const std::string var{ "veh___6" + std::to_string(c) + "9___." };
                  const auto next = [&trace, &var](const std::string& name) { return (int)std::stof(trace.getLastValueOfVariableAtStep(var + name, NEXT_MC_STEP)); };
                  trace.resetAllErrors();
                  const std::tuple<int, int, int> seclet{ next("on_straight_section"), next("traversion_from"), next("traversion_to") };
                  const MCVehicleState state{ next("abs_pos"), next("v"), next("on_lane") };
                  if (!trace.hasErrorOccurred()) planned_next_states[c] = { seclet, state };
               }
            }

            const auto trace_directory{ std::filesystem::absolute(resolved_trace_path).parent_path() };
            const auto scaling_file{ trace_directory / TIMESCALING_FILENAME };
            if (!isMortyLiveMode() || !std::filesystem::exists(scaling_file)) {
               ScaleDescription::createTimescalingFile(trace_directory.string());
            }
            if (std::filesystem::exists(scaling_file)) {
               const ScaleDescription scaling{ StaticHelper::readFile(scaling_file.string()) };
               if (scaling.getGeometryScalingFactor() != 1 || scaling.getDistanceScalingFactor() != 1) {
                  trace.getTrace().resize(1);
                  auto& values{ trace.getTrace().front().second };
                  for (auto assignment = values.begin(); assignment != values.end();) {
                     if (StaticHelper::stringStartsWith(assignment->first, "env.section_")
                        || StaticHelper::stringStartsWith(assignment->first, "env.outgoing_connection_")) ++assignment;
                     else assignment = values.erase(assignment);
                  }
                  StaticHelper::applyTimescaling(trace, scaling);
               }
            }

            for (int s = 0; s < 1000; ++s) {
               const std::string id{ std::to_string(s) };
               trace.resetAllErrors();
               const auto angle_str = trace.getLastValueOfVariableAtStep("env.section_" + id + ".angle", 0);
               const auto sx_str = trace.getLastValueOfVariableAtStep("env.section_" + id + ".source.x", 0);
               const auto sy_str = trace.getLastValueOfVariableAtStep("env.section_" + id + ".source.y", 0);
               const auto end_str = trace.getLastValueOfVariableAtStep("env.section_" + id + "_end", 0);
               if (trace.hasErrorOccurred()) break; // No such section; done enumerating.
               sections.push_back({ s, std::stof(angle_str), std::stof(sx_str), std::stof(sy_str), std::stof(end_str) });
            }

            for (const auto& sec : sections) {
               for (int c = 0; c < 100; ++c) {
                  trace.resetAllErrors();
                  const auto succ_str = trace.getLastValueOfVariableAtStep(
                     "env.outgoing_connection_" + std::to_string(c) + "_of_section_" + std::to_string(sec.id), 0);
                  if (trace.hasErrorOccurred()) break;
                  const int succ{ (int)std::stof(succ_str) };
                  if (succ >= 0) connectors.push_back({ sec.id, succ }); // -1 codes "no connection".
               }
            }
         } else {
            Failable::getSingleton()->addNote("No usable trace at '" + resolved_trace_path + "'; falling back to section-0-only mapping.");
         }
      } else {
         Failable::getSingleton()->addNote("No section geometry trace found; falling back to section-0-only mapping.");
      }
   }

   if (sections.empty() && template_root.contains("#TEMPLATE")) { // No trace yet (e.g., first cycle): use the fixed sections of the template.
      const auto& tpl{ template_root["#TEMPLATE"] };
      const auto numbers = [&tpl](const std::string& key) {
         std::vector<float> res{};
         if (!tpl.contains(key) || !tpl[key].is_string()) return res;
         static const std::regex number_regex{ R"(@\((-?[0-9.]+)\)@)" };
         const std::string value{ tpl[key].get<std::string>() };
         for (std::sregex_iterator it{ value.begin(), value.end(), number_regex }, end{}; it != end; ++it) {
            res.push_back(std::stof((*it)[1].str()));
         }
         return res;
      };
      const auto ids{ numbers("FIXED_SECTION_IDs") };
      const auto xs{ numbers("FIXED_SECTION_SOURCE_Xs") };
      const auto ys{ numbers("FIXED_SECTION_SOURCE_Ys") };
      const auto angles{ numbers("FIXED_SECTION_ANGLEs") };
      const auto lengths{ numbers("FIXED_SECTION_LENGTHs") };
      if (!ids.empty() && xs.size() == ids.size() && ys.size() == ids.size() && angles.size() == ids.size() && lengths.size() == ids.size()) {
         for (size_t k = 0; k < ids.size(); ++k) {
            sections.push_back({ (int)ids[k], angles[k], xs[k], ys[k], lengths[k] });
         }
         if (tpl.contains("FIXED_SECTION_CONNECTORS") && tpl["FIXED_SECTION_CONNECTORS"].is_string()) {
            static const std::regex entry_regex{ R"(@\(@\((-?[0-9]+)\)@@\(((?:@\(-?[0-9]+\)@)*)\)@\)@)" };
            static const std::regex successor_regex{ R"(@\((-?[0-9]+)\)@)" };
            const std::string value{ tpl["FIXED_SECTION_CONNECTORS"].get<std::string>() };
            for (std::sregex_iterator it{ value.begin(), value.end(), entry_regex }, end{}; it != end; ++it) {
               const int from{ std::stoi((*it)[1].str()) };
               const std::string successors{ (*it)[2].str() };
               for (std::sregex_iterator s{ successors.begin(), successors.end(), successor_regex }; s != end; ++s) {
                  const int to{ std::stoi((*s)[1].str()) };
                  if (to >= 0) connectors.push_back({ from, to });
               }
            }
         }
         Failable::getSingleton()->addNote("Using the fixed section geometry of the template for the input mapping.");
      }
   }

   // Maps a section-local (long_pos, lat_pos) to global coordinates like the HE painter
   // (rotation about the section's lateral center). Identical to extractVehPosFromNusmvFile::to_global.
   const auto to_global = [lat_center](const float long_pos, const float lat_pos, const float angle_deg,
                                       const float source_x, const float source_y) -> Vec2D {
      const float angle_rad{ angle_deg * 3.14159265358979323846f / 180.0f };
      const float ca{ std::cos(angle_rad) };
      const float sa{ std::sin(angle_rad) };
      const float rx{ long_pos * ca - lat_pos * sa };
      const float ry{ long_pos * sa + lat_pos * ca };
      return { source_x + rx + lat_center * sa, source_y + ry + lat_center * (1.0f - ca) };
   };

   std::string main_file_additions{};
   std::map<int, std::pair<int, int>> parked_inputs{};

   for (int i = 0; i < cars.size(); i++) {
      auto car = cars[i];
      if (car.empty()) continue;

      auto data = StaticHelper::split(car, ",");
    
      float x{ std::numeric_limits<float>::quiet_NaN() }; // Default to NaN for invalid data...
      float y{ std::numeric_limits<float>::quiet_NaN() }; // ...but out-of-bounds values will be clamped to float limits.
      float vx{ std::numeric_limits<float>::quiet_NaN() };
      float vy{ std::numeric_limits<float>::quiet_NaN() };

      std::from_chars(data[1].data(), data[1].data() + data[1].size(), x);
      std::from_chars(data[2].data(), data[2].data() + data[2].size(), y);
      std::from_chars(data[3].data(), data[3].data() + data[3].size(), vx);
      std::from_chars(data[4].data(), data[4].data() + data[4].size(), vy);

      // At junctions several seclets overlap; penalize those not aligned with the car's heading (sign-agnostic for backward cars).
      float heading{ std::numeric_limits<float>::quiet_NaN() };
      if (data.size() > 5) std::from_chars(data[5].data(), data[5].data() + data[5].size(), heading);
      const auto misalignment = [heading, road_width](const float dir_x, const float dir_y) {
         if (std::isnan(heading)) return 0.0f;
         const float len{ std::sqrt(dir_x * dir_x + dir_y * dir_y) };
         if (len < 1e-6f) return 0.0f;
         return road_width * std::abs(std::cos(heading) * dir_y - std::sin(heading) * dir_x) / len;
      };

      const Vec2D P{ x, y };

      // Resolve which "seclet" (straight section or connector arc) the car is closest to, and derive
      // its section-local longitudinal/lateral position from the global (x, y). Off-road cars snap to
      // the nearest on-road position. Defaults reproduce the old section-0-only behavior (angle 0,
      // origin at (0,0) => long_pos == x, lat_pos == y) when no geometry is available.
      bool found_seclet{ false };
      float best_dist{ (std::numeric_limits<float>::max)() };
      int best_on_section{ 0 };
      int best_from{ -1 };
      int best_to{ -1 };
      float best_long_pos{ x };   // Longitudinal position along the seclet [HE meters].
      float best_lat{ y };        // Lateral position relative to the road [HE meters].
      float best_lat_vel{ vy };   // Lateral velocity (for heading adjustment) [HE m/s].
      float best_long_vel{ vx };  // Velocity along the seclet [HE m/s].

      // Overlapping seclets (e.g., in a junction) are ambiguous; only consider those reachable within one hop from where the last plan put the car.
      const auto unreachable_penalty = [&planned_seclets, i](const int on_section, const int from, const int to) {
         const auto planned{ planned_seclets.find(i) };
         if (planned == planned_seclets.end()) return 0.0f;
         const auto [p_sec, p_from, p_to] = planned->second;
         const int current_section{ p_sec >= 0 ? p_sec : p_to };
         const bool reachable{ (on_section == p_sec && from == p_from && to == p_to)
            || (on_section >= 0 && on_section == current_section)
            || (on_section < 0 && from == current_section) };
         return reachable ? 0.0f : 1000.0f;
      };

      // ---- Straight sections: invert to_global and measure distance to the on-road band. ----
      for (const auto& sec : sections) {
         if (!may_use(i, sec.id)) continue;
         const float angle_rad{ sec.angle_deg * 3.14159265358979323846f / 180.0f };
         const float ca{ std::cos(angle_rad) };
         const float sa{ std::sin(angle_rad) };
         const float dx{ x - sec.sx - lat_center * sa };
         const float dy{ y - sec.sy - lat_center * (1.0f - ca) };
         const float lon{ dx * ca + dy * sa };   // Inverse rotation by -angle.
         const float lat{ -dx * sa + dy * ca };
         const float lat_vel{ -vx * sa + vy * ca };

         const float lon_c{ (std::max)(0.0f, (std::min)(sec.end, lon)) };
         const float lat_c{ (std::max)(lat_center - road_width / 2.0f, (std::min)(lat_center + road_width / 2.0f, lat)) };
         const float d{ std::sqrt((lon - lon_c) * (lon - lon_c) + (lat - lat_c) * (lat - lat_c)) + misalignment(ca, sa) + unreachable_penalty(sec.id, -1, -1) };

         if (d < best_dist) {
            best_dist = d;
            found_seclet = true;
            best_on_section = sec.id;
            best_from = -1;
            best_to = -1;
            best_long_pos = lon_c;
            best_lat = lat;
            best_lat_vel = lat_vel;
            best_long_vel = vx * ca + vy * sa;
         }
      }

      // ---- Connector arcs: nearest point on the reconstructed Bezier centerline. ----
      const SectionGeom* best_connector_from{ nullptr };
      const SectionGeom* best_connector_to{ nullptr };
      float best_connector_length{ 0.0f };
      for (const auto& con : connectors) {
         if (!may_use(i, con.first) || !may_use(i, con.second)) continue;
         const SectionGeom* f{ nullptr };
         const SectionGeom* t{ nullptr };
         for (const auto& sec : sections) {
            if (sec.id == con.first) f = &sec;
            if (sec.id == con.second) t = &sec;
         }
         if (!f || !t) continue;

         // Centerline arc endpoints (lat == lat_center), matching the forward connector reconstruction.
         const Vec2D arc_origin     { to_global(f->end, lat_center, f->angle_deg, f->sx, f->sy) };
         const Vec2D arc_origin_from{ to_global(0.0f,   lat_center, f->angle_deg, f->sx, f->sy) };
         const Vec2D arc_target     { to_global(0.0f,   lat_center, t->angle_deg, t->sx, t->sy) };
         const Vec2D arc_target_from{ to_global(t->end, lat_center, t->angle_deg, t->sx, t->sy) };
         const auto nice = bezier::getNiceBetweenPoints(arc_origin, arc_origin_from, arc_target, arc_target_from);
         const float total_len{ bezier::arcLength(1.0f, arc_origin, nice[0], nice[2], arc_target) };

         constexpr int SAMPLES{ 200 };
         float best_rel{ 0.0f };
         float best_arc_d2{ (std::numeric_limits<float>::max)() };
         Vec2D best_pt{ arc_origin };
         for (int k = 0; k <= SAMPLES; ++k) {
            const float rel{ (float)k / SAMPLES };
            const Vec2D pt{ bezier::pointAtRatio(rel, arc_origin, nice[0], nice[2], arc_target) };
            const float d2{ pt.distanceSquare(P) };
            if (d2 < best_arc_d2) { best_arc_d2 = d2; best_rel = rel; best_pt = pt; }
         }

         // Tangent and left-normal at the nearest point to get a signed lateral offset (lane side).
         const float eps{ 1.0f / (2.0f * SAMPLES) };
         const Vec2D pt_a{ bezier::pointAtRatio((std::max)(0.0f, best_rel - eps), arc_origin, nice[0], nice[2], arc_target) };
         const Vec2D pt_b{ bezier::pointAtRatio((std::min)(1.0f, best_rel + eps), arc_origin, nice[0], nice[2], arc_target) };
         Vec2D tangent{ pt_b.x - pt_a.x, pt_b.y - pt_a.y };
         const float tlen{ std::sqrt(tangent.x * tangent.x + tangent.y * tangent.y) };
         Vec2D left_normal{ 0.0f, 0.0f };
         if (tlen > 1e-6f) { left_normal = Vec2D{ -tangent.y / tlen, tangent.x / tlen }; }
         const float lat_offset{ (x - best_pt.x) * left_normal.x + (y - best_pt.y) * left_normal.y };
         const float lat_here{ lat_center + lat_offset };
         const float lat_vel_here{ vx * left_normal.x + vy * left_normal.y };
         const float long_vel_here{ vx * left_normal.y - vy * left_normal.x };

         // For task 11, do not extend the connector road band past its endpoints.
         const float along_offset{ tlen > 1e-6f
            ? ((x - best_pt.x) * tangent.x + (y - best_pt.y) * tangent.y) / tlen : 0.0f };
         const float end_distance{ best_rel == 0.0f ? (std::max)(0.0f, -along_offset)
            : best_rel == 1.0f ? (std::max)(0.0f, along_offset) : 0.0f };
         const float side_distance{ (std::max)(0.0f, std::abs(lat_offset) - road_width / 2.0f) };
         const float band_distance{ task11 ? std::sqrt(end_distance * end_distance + side_distance * side_distance)
            : (std::max)(0.0f, std::sqrt(best_arc_d2) - road_width / 2.0f) };
         const float d{ band_distance
            + misalignment(tangent.x, tangent.y) + unreachable_penalty(-1, con.first, con.second) };

         if (d < best_dist) {
            best_dist = d;
            found_seclet = true;
            best_on_section = -1;
            best_from = con.first;
            best_to = con.second;
            best_long_pos = best_rel * total_len; // Arc-relative position (model resets abs_pos on connectors).
            best_lat = lat_here;
            best_lat_vel = lat_vel_here;
            best_long_vel = long_vel_here;
            best_connector_from = f;
            best_connector_to = t;
            best_connector_length = total_len;
         }
      }

      std::optional<MCVehicleState> planned{};
      const auto planned_next{ planned_next_states.find(i) };
      if (planned_next != planned_next_states.end() // abs_pos is seclet-relative, so only compare on the same seclet.
         && planned_next->second.first == std::make_tuple(best_on_section, best_from, best_to)) {
         planned = planned_next->second.second;
      }

      // The model counts the position on a connector along the car's own lane, and the trace extraction places the car
      // on that lane's curve. On a turn the lanes are metres shorter or longer than the centre line that picked the
      // seclet, so the position is measured on the lane's curve there. The lane still comes from the centre line, whose
      // lateral offset is within 0.2 m of the lane's on the task-11 turns. Connectors have no half lanes: an odd lane
      // coordinate puts the car on the lower lane (see the lane flags below).
      if (best_on_section < 0 && best_connector_from && best_connector_to) {
         const int lane{ convertHEToMC({ best_long_pos, best_long_vel, best_lat, best_lat_vel }, planned, conversion).on_lane / 2 };
         const float lane_lat{ (2.0f * num_technical_lanes - 1.0f - 2.0f * lane) * road_width / (2.0f * num_technical_lanes) - LANE_WIDTH / 2.0f };
         const SectionGeom& f{ *best_connector_from };
         const SectionGeom& t{ *best_connector_to };
         const Vec2D arc_origin     { to_global(f.end, lane_lat, f.angle_deg, f.sx, f.sy) };
         const Vec2D arc_origin_from{ to_global(0.0f,  lane_lat, f.angle_deg, f.sx, f.sy) };
         const Vec2D arc_target     { to_global(0.0f,  lane_lat, t.angle_deg, t.sx, t.sy) };
         const Vec2D arc_target_from{ to_global(t.end, lane_lat, t.angle_deg, t.sx, t.sy) };
         const auto nice = bezier::getNiceBetweenPoints(arc_origin, arc_origin_from, arc_target, arc_target_from);
         const float lane_length{ bezier::arcLength(1.0f, arc_origin, nice[0], nice[2], arc_target) };

         if (std::abs(lane_length - best_connector_length) > 1e-3f) { // Straight connectors are equally long on every lane.
            constexpr int SAMPLES{ 200 };
            float lane_rel{ 0.0f };
            float lane_d2{ (std::numeric_limits<float>::max)() };
            Vec2D lane_pt{ arc_origin };
            for (int k = 0; k <= SAMPLES; ++k) {
               const float rel{ (float)k / SAMPLES };
               const Vec2D pt{ bezier::pointAtRatio(rel, arc_origin, nice[0], nice[2], arc_target) };
               const float d2{ pt.distanceSquare(P) };
               if (d2 < lane_d2) { lane_d2 = d2; lane_rel = rel; lane_pt = pt; }
            }

            const float eps{ 1.0f / (2.0f * SAMPLES) };
            const Vec2D pt_a{ bezier::pointAtRatio((std::max)(0.0f, lane_rel - eps), arc_origin, nice[0], nice[2], arc_target) };
            const Vec2D pt_b{ bezier::pointAtRatio((std::min)(1.0f, lane_rel + eps), arc_origin, nice[0], nice[2], arc_target) };
            const float tx{ pt_b.x - pt_a.x };
            const float ty{ pt_b.y - pt_a.y };
            const float tlen{ std::sqrt(tx * tx + ty * ty) };
            const float along{ tlen > 1e-6f ? ((x - lane_pt.x) * tx + (y - lane_pt.y) * ty) / tlen : 0.0f };
            best_long_pos = (std::max)(0.0f, (std::min)(lane_length, lane_rel * lane_length + along));
         }
      }
      const MCVehicleState mc_state{ convertHEToMC({ best_long_pos, best_long_vel, best_lat, best_lat_vel }, planned, conversion) };

      const int abs_pos{ mc_state.abs_pos };
      main_file_additions += "INIT env.veh___6" + std::to_string(i) + "9___.abs_pos = " + std::to_string(abs_pos) + ";\n";
      main_file_additions += "INIT env.veh___6" + std::to_string(i) + "9___.v = " + std::to_string(mc_state.v) + ";\n";

      if (found_seclet) { // Place the car onto the resolved section/arc.
         main_file_additions += "INIT env.veh___6" + std::to_string(i) + "9___.on_straight_section = " + std::to_string(best_on_section) + ";\n";
         main_file_additions += "INIT env.veh___6" + std::to_string(i) + "9___.traversion_from = " + std::to_string(best_from) + ";\n";
         main_file_additions += "INIT env.veh___6" + std::to_string(i) + "9___.traversion_to = " + std::to_string(best_to) + ";\n";
      } else { // No geometry available (usually the very first step): default onto section 0.
         main_file_additions += "INIT env.veh___6" + std::to_string(i) + "9___.on_straight_section = 0;\n";
         main_file_additions += "INIT env.veh___6" + std::to_string(i) + "9___.traversion_from = -1;\n";
         main_file_additions += "INIT env.veh___6" + std::to_string(i) + "9___.traversion_to = -1;\n";
      }

      if (i == 0) null_pos = abs_pos;

      const int on_lane{ mc_state.on_lane };

      std::set<int> lanes{};
      if (on_lane % 2 == 0) {
         lanes.insert(on_lane / 2);  // On a technical lane center.
      } else {
         lanes.insert(on_lane / 2);      // Between two adjacent technical lanes.

         if (best_on_section >= 0) { // TODO: REMOVE and replace with something actually smart. We have no half-lanes on arcs.
            lanes.insert(on_lane / 2 + 1);
         }
      }

      if (!isMortyLiveMode()) std::cout << "car " << i << " -> "
                << (found_seclet ? (best_on_section >= 0 ? "section " + std::to_string(best_on_section)
                                                         : "arc " + std::to_string(best_from) + "->" + std::to_string(best_to))
                                 : std::string("section 0 (fallback)"))
                << ", abs_pos: " << abs_pos << ", lat: " << best_lat << ", on_lane: " << on_lane << std::endl;

      for (int lane = 0; lane < num_technical_lanes; lane++) {
         main_file_additions += "INIT " + std::string(lanes.count(lane) ? "" : "!") + "env.veh___6" + std::to_string(i) + "9___.lane_b" + std::to_string(lane) + ";\n";
      }
      if (best_on_section == 0) {
         parked_inputs.emplace(i, std::make_pair(abs_pos, on_lane));
      }
   }

   main_file_additions += "INIT env.ego.abs_pos = " + std::to_string(null_pos) + ";\n";

   const std::string INIT_CONSTRAINTS_BEGIN{ "-- INIT CONSTRAINTS" };
   const std::string INIT_CONSTRAINTS_END{ "-- EO INIT CONSTRAINTS" };
   const auto& template_values{ template_root["#TEMPLATE"] };
   if (template_values.contains("UCD_ADDONS") && !template_values["UCD_ADDONS"].is_string()) {
      workflow.addFatalError("UCD_ADDONS must be a string.");
      return;
   }
   const std::string template_addons{ template_values.value("UCD_ADDONS", std::string{}) };
   std::optional<mc::McWorkflow> addon_workflow{};

   for (const auto& config_name : ucd_config_prios_vec) {
      if (config_name.empty()) continue;
      std::string main_smv{ StaticHelper::readFile(OUTPUT_BASE_PATH + config_name + "/main.smv") };
      std::string addons{ template_addons };
      if (addons.find(macro::INSCR_BEG_TAG) != std::string::npos) {
         if (!addon_workflow) addon_workflow.emplace();
         else addon_workflow->resetParserAndData();
         if (!addon_workflow->putJSONIntoDataPack("./morty/", "envmodel_config.tpl.json")
            || !addon_workflow->putJSONIntoDataPack("./morty/", "envmodel_config.tpl.json", config_name)) return;
         addon_workflow->data_->addStringToDataPack(workflow.getEnvmodelDir("./morty/", "envmodel_config.tpl.json").string(), macro::MY_PATH_VARNAME);
         addons = macro::Script::processScript(addons, macro::Script::DataPreparation::both, false, addon_workflow->data_, addon_workflow->parser_);
      }
      if (!workflow.replaceUCDAddons(main_smv, addons, config_name)) return;
      const std::string compact_begin{ "-- TASK7 INPUT CONSTANTS" };
      const std::string compact_end{ "-- EO TASK7 INPUT CONSTANTS" };
      const auto compact_offset{ main_smv.find(compact_begin) };
      if (compact_offset != std::string::npos) {
         const auto compact_end_offset{ main_smv.find(compact_end, compact_offset) };
         if (compact_end_offset == std::string::npos) {
            Failable::getSingleton()->addFatalError("Missing end of task-7 input constants in " + config_name);
            return;
         }
         std::string constants{ compact_begin + "\n" };
         for (const auto& parked : parked_inputs) {
            const auto vehicle_id{ std::to_string(parked.first) };
            if (main_smv.find("\nINVAR env.veh___6" + vehicle_id + "9___.v = 0;") != std::string::npos) {
               constants += "#define VFM_TASK7_PARKED_POS_" + vehicle_id + " " + std::to_string(parked.second.first) + "\n";
               constants += "#define VFM_TASK7_PARKED_LANE_" + vehicle_id + " " + std::to_string(parked.second.second) + "\n";
            }
         }
         main_smv.replace(compact_offset, compact_end_offset + compact_end.size() - compact_offset, constants + compact_end);
      }
      main_smv = StaticHelper::removeMultiLineComments(main_smv, INIT_CONSTRAINTS_BEGIN, INIT_CONSTRAINTS_END);
      main_smv = StaticHelper::replaceAll(main_smv, "--EO-SPEC-STUFF", INIT_CONSTRAINTS_BEGIN + "\n" + main_file_additions + "\n" + INIT_CONSTRAINTS_END + "\n--EO-SPEC-STUFF");
      StaticHelper::writeTextToFile(main_smv, OUTPUT_BASE_PATH + config_name + "/main.smv");
   }
}

namespace fs = std::filesystem;

/**
 * @brief Renames and shifts a sequence of files safely (handles both positive and negative shifts).
 *
 * @param basePath The base path containing the files (OUTPUT_BASE_PATH + config_name).
 * @param cnt_special The starting file index for the renaming (e.g., 3).
 * @param shift The numeric shift to apply (can be positive or negative).
 * @param max_cnt The maximum file index currently in the sequence.
 */
void renameFilesUCDShortcut(const std::string& basePath, int cnt_special, int shift) {
    if (shift == 0) return; // Nothing to do

    const auto getPath = [&](int index) {
        return fs::path(basePath) / ("future_point_" + std::to_string(index) + ".txt");
    };

    int max_cnt{ -1 };
    for (int cnt = 0; ; ++cnt) { // Find max_cnt by checking for the existence of files.
         fs::path file_path{ getPath(cnt) };

         if (!fs::exists(file_path)) {
               max_cnt = cnt - 1;
               break;
         }
    }

    if (max_cnt < 0) {
       Failable::getSingleton()->addFatalError("No future_point_*.txt files found in " + basePath + "; nothing to rename.");
       return;
    }

    if (shift > 0) {
        // Positive shift: Iterate DESCENDING (from high to low)
        for (int cnt = max_cnt; cnt >= cnt_special; --cnt) {
            fs::path old_path = getPath(cnt);
            fs::path new_path = getPath(cnt + shift);

            if (fs::exists(old_path)) {
                fs::rename(old_path, new_path);
            }
        }
    } else {
        // Negative shift: Iterate ASCENDING (from low to high)
        for (int cnt = cnt_special; cnt <= max_cnt; ++cnt) {
            fs::path old_path = getPath(cnt);
            fs::path new_path = getPath(cnt + shift); // shift is negative, so this subtracts

            if (fs::exists(old_path)) {
                fs::rename(old_path, new_path);
            }
        }

        // 2. Clean up leftover duplicate files at the top end of the range
        // For shift = -2 and max_cnt = 5, files 4 and 5 are moved to 2 and 3.
        // The original files 4 and 5 must be deleted.
        for (int cnt = max_cnt + shift + 1; cnt <= max_cnt; ++cnt) {
            fs::path duplicate_path = getPath(cnt);
            if (fs::exists(duplicate_path)) {
                fs::remove(duplicate_path);
                if (!vfm::test::isMortyLiveMode()) std::cout << "Removed leftover duplicate: " << duplicate_path.string() << std::endl;
            }
        }
    }
}

constexpr float VELOCITY_TOLERANCE = 0.1f;

std::string oneSingleBlop(const MCTrace& trace, const std::set<std::string>& variables, const int j)
{
   std::string sub_res{};

   for (const auto& var : variables) {
      int val_int = std::stoi(trace.getLastValueOfVariableAtStep(var, j));
      auto val = std::to_string(val_int);
      auto val_int_10_percent_abs = std::to_string((int)std::abs(val_int * VELOCITY_TOLERANCE));

      if (StaticHelper::stringEndsWith(var, ".v")) { // Allow a 10% tolerance for velocity variables.
         sub_res += "& abs(env." + var + " - (" + val + ")) <= " + val_int_10_percent_abs + "\n";
      } else {
         sub_res += "& env." + var + "=" + val + "\n";
      }
   }

   return sub_res;
}

std::string vfm::test::prepareOutputForMortyUCD(
   const long long seed, const int iteration, const long long runtime, const bool crash)
{
   std::optional<mc::McWorkflow> local_workflow{};
   const mc::McWorkflow& workflow{ isMortyLiveMode() ? sharedLiveWorkflow() : local_workflow.emplace() };
   const std::string ucd_config_prios_str{ workflow.getValueForJSONKeyAsString("UCD_CONFIG_PRIOS", "./morty/", "envmodel_config.tpl.json", "#TEMPLATE") };
   const std::vector<std::string> ucd_config_prios_vec{ StaticHelper::split(ucd_config_prios_str, ";") };
   const std::string OUTPUT_BASE_PATH{ workflow.getGeneratedDir("./morty/", "envmodel_config.tpl.json").string() };
   const bool store_future_points{ !isMortyLiveMode() || StaticHelper::isBooleanTrue(
      workflow.getValueForJSONKeyAsString("UCD_USE_SHORTCUT", "./morty/", "envmodel_config.tpl.json", "#TEMPLATE")) };

   const auto points_equal = [](const std::string& p1, const std::string& p2) -> bool {
      auto split1 = StaticHelper::split(p1, "\n");
      auto split2 = StaticHelper::split(p2, "\n");

      if (split1.size() != split2.size()) return false;

      for (size_t i = 0; i < split1.size(); ++i) {
         // Ignore the velocity variable for comparison, since we allow a 10% tolerance.
         // Match ".v " (dot-v-space) which uniquely identifies velocity lines
         // ("...___.v - (34)"); a plain ".v" would also match ".veh" and thus ignore ALL lines.
         if (!StaticHelper::stringContains(split1[i], ".v ")
            && split1[i] != split2[i]) return false;
      }

      return true;
   };

   std::string res{};

   for (const auto& config_name : ucd_config_prios_vec) {
      if (config_name.empty()) continue;

      res += "\n" + config_name + ":";

      const int num_cars{ std::stoi(workflow.getValueForJSONKeyAsString("NONEGOS", "./morty/", "envmodel_config.json", config_name)) };
      auto traces{ StaticHelper::extractMCTracesFromNusmvFile(OUTPUT_BASE_PATH + config_name + "/debug_trace_array.txt") };
      MCTrace trace = traces.empty() ? MCTrace{} : traces.at(0);

      // Store future trajectories
      if (store_future_points && !trace.empty()) {
         // abs_pos is relative to the current section or connector, so with several sections a waypoint is only unambiguous with that seclet.
         const auto configs = workflow.getJSON("./morty//envmodel_config.json");
         const bool store_seclets{ configs.contains(config_name) && configs[config_name].contains("SECTIONS")
            && configs[config_name]["SECTIONS"].is_number() && configs[config_name]["SECTIONS"].get<int>() > 1 };
         std::set<std::string> variables_fut{};
         for (int i = 0; i < num_cars; i++) { // Add all the other variables_fut needed for traj. points.
            // variables_fut.insert("veh___6" + std::to_string(i) + "9___.a");
            variables_fut.insert("veh___6" + std::to_string(i) + "9___.abs_pos");
            variables_fut.insert("veh___6" + std::to_string(i) + "9___.v");
            variables_fut.insert("veh___6" + std::to_string(i) + "9___.on_normalized_lane");
            if (store_seclets) {
               variables_fut.insert("veh___6" + std::to_string(i) + "9___.on_straight_section");
               variables_fut.insert("veh___6" + std::to_string(i) + "9___.traversion_from");
               variables_fut.insert("veh___6" + std::to_string(i) + "9___.traversion_to");
            }
         }

         std::string last_point{ oneSingleBlop(trace, variables_fut, trace.size() - 1) };

         int last_step{ static_cast<int>(trace.size() - 2) / 2 };
         int former_step{ 0 };
         bool found_connector{ false };

         while (StaticHelper::existsFileSafe(OUTPUT_BASE_PATH + config_name + "/future_point_" + std::to_string(former_step) + ".txt")) {
            const std::string former_point{ StaticHelper::readFile(OUTPUT_BASE_PATH + config_name + "/future_point_" + std::to_string(former_step) + ".txt") };
            
            if (points_equal(former_point, last_point)) {
               if (!isMortyLiveMode()) {
                  std::cout << "former_step " << former_step << " last_step " << last_step << std::endl;
                  std::cout << "working in " << OUTPUT_BASE_PATH + config_name << std::endl;
               }
               // std::cin.get();
               renameFilesUCDShortcut(OUTPUT_BASE_PATH + config_name, former_step, last_step - former_step);
               found_connector = true;
               break;
            }
            
            former_step++;
         }

         if (!found_connector) { // If there's no connector, only the new files count.
            former_step = 0;
            if (!isMortyLiveMode()) {
               std::cout << "removing all former steps in " << OUTPUT_BASE_PATH + config_name << "." << std::endl;
               std::cout << "last_point" << last_point << std::endl;
            }
            // std::cin.get();

            while (StaticHelper::existsFileSafe(OUTPUT_BASE_PATH + config_name + "/future_point_" + std::to_string(former_step) + ".txt")) {
               fs::remove(OUTPUT_BASE_PATH + config_name + "/future_point_" + std::to_string(former_step) + ".txt");
               former_step++;
            }
         }

         // std::cout << "pausing" << std::endl;
         // std::cin.get();

         for (int j = 0; j < trace.size(); j += 2) {
            std::string sub_res{ oneSingleBlop(trace, variables_fut, j) };

            StaticHelper::writeTextToFile(
               sub_res, 
               OUTPUT_BASE_PATH + config_name + "/future_point_" + std::to_string(j / 2) + ".txt");
         }
      }
      // EO Store future trajectories

      if (isMortyLiveMode()) {
         if (trace.size() == 2) res += "FINISHED";
         else for (int car_index = 0; car_index < num_cars; ++car_index) res += trace.empty() ? "|;" : "0|;";
         continue;
      }

      // Apply time/distance scaling so that deltas are in real-world units.
      const std::string scaling_file{ OUTPUT_BASE_PATH + config_name + "/" + TIMESCALING_FILENAME };

      if (std::filesystem::exists(scaling_file)) {
         ScaleDescription ts_description{ StaticHelper::readFile(scaling_file) };
         StaticHelper::applyTimescaling(trace, ts_description);
      }
      else {
         Failable::getSingleton()->addError("Scaling factor file " + scaling_file + " does not exist. Using default scaling factors of 1.0.");
      }

      StaticHelper::writeTextToFile(
         std::to_string(seed) + ";"
         + std::to_string(trace.size() / 2) + ";"
         + std::to_string(runtime) + ";"
         + std::to_string(crash) + ";"
         + std::to_string(iteration) + ";"
         + "\n", OUTPUT_BASE_PATH + config_name + "/morty_mc_results.txt", true);

      std::vector<VarValsFloat> deltas{};
      std::set<std::string> variables{};

      for (int i = 0; i < num_cars; i++) {
         variables.insert("veh___6" + std::to_string(i) + "9___.v");
         variables.insert("veh___6" + std::to_string(i) + "9___.on_normalized_lane");
      }

      deltas = trace.getAllDeltas(variables);

      if (trace.size() == 2) {
         res += "FINISHED";
      }
      else {
         for (int i = 0; i < num_cars; i++) {
            for (const auto& delta : deltas) {
               res += std::to_string(delta.at("veh___6" + std::to_string(i) + "9___.v")) + ",";
            }

            res += "|";

            for (const auto& delta : deltas) {
               res += std::to_string(delta.at("veh___6" + std::to_string(i) + "9___.on_normalized_lane")) + ",";
            }

            res += ";";
         }
      }
   }

   return res;
}

namespace {
std::atomic<bool> morty_live_mode{ false };
}

bool vfm::test::isMortyLiveMode()
{
   return morty_live_mode.load(std::memory_order_relaxed);
}

extern "C" VFM_API void setMortyLiveMode(const bool enabled)
{
   morty_live_mode.store(enabled, std::memory_order_relaxed);
   vfm::Failable::setDiagnosticOutputEnabled(!enabled);
}

extern "C"
VFM_API char* expandScript(const char* input, char* result, size_t resultMaxLength)
{
   vfm::macro::running_scripts.clear();
   vfm::macro::first_free_script_id = 0;
   vfm::macro::Script::road_graphs_.clear();
   vfm::macro::Script::straight_road_sections_.clear();

   std::string res{ macro::Script::processScript(input) };
   snprintf(result, resultMaxLength, "%s", res.c_str());
   return result;
}

extern "C" VFM_API int expandScriptChecked(const char* input, char* result, size_t resultMaxLength)
{
   if (!input || !result || resultMaxLength == 0) return 1;
#ifdef CUT_OUT_ALL_DEBUG_OUTPUT_FOR_RELEASE
   snprintf(result, resultMaxLength, "Checked VFM evaluation requires Failable diagnostics");
   return 1;
#else
   static std::mutex parser_mutex;
   static std::shared_ptr<vfm::FormulaParser> parser;
   static size_t parser_uses{ 0 };
   const std::lock_guard<std::mutex> lock{ parser_mutex };
   try {
      if (!parser || parser_uses >= 64) {
         parser = std::make_shared<vfm::FormulaParser>();
         parser->addDefaultDynamicTerms();
         parser->setOutputLevels(vfm::ErrorLevelEnum::invalid, vfm::ErrorLevelEnum::invalid);
         parser_uses = 0;
      }
      parser->resetAllErrors();
      const auto definitions_version = parser->getDefinitionsVersion();
      ++parser_uses;
      auto data = std::make_shared<vfm::DataPack>();
      data->setErrorOnUndeclaredReads(true);
      auto diagnostics = std::make_shared<vfm::Failable>("MortySuccessCondition");
      data->setOutputLevels(vfm::ErrorLevelEnum::invalid, vfm::ErrorLevelEnum::invalid);
      diagnostics->setOutputLevels(vfm::ErrorLevelEnum::invalid, vfm::ErrorLevelEnum::invalid);
      const auto singleton = vfm::Failable::getSingleton();
      const int errors_before = singleton->hasErrorOccurred(vfm::ErrorLevelEnum::error, false);
      auto script = std::make_shared<vfm::macro::Script>(data, parser);
      script->setOutputLevels(vfm::ErrorLevelEnum::invalid, vfm::ErrorLevelEnum::invalid);
      const std::string expanded = macro::Script::processScript(input, macro::Script::DataPreparation::none,
         false, data, parser, diagnostics, macro::Script::SpecialOption::none, script);
      const bool failed = parser->hasErrorOccurred(vfm::ErrorLevelEnum::error)
         || data->hasErrorOccurred(vfm::ErrorLevelEnum::error)
         || diagnostics->hasErrorOccurred(vfm::ErrorLevelEnum::error)
         || singleton->hasErrorOccurred(vfm::ErrorLevelEnum::error, false) > errors_before;
      std::string output = failed ? "VFM script evaluation failed" : expanded;
      if (failed) {
         for (const auto& source : { parser->getErrors(), data->getErrors(), diagnostics->getErrors() }) {
            const auto errors = source.find(vfm::ErrorLevelEnum::error);
            if (errors != source.end() && !errors->second.empty()) {
               output = errors->second.front().second;
               break;
            }
         }
      }
      const int written = snprintf(result, resultMaxLength, "%s", output.c_str());
      if (failed || parser->getDefinitionsVersion() != definitions_version) parser.reset();
      return failed || written < 0 || static_cast<size_t>(written) >= resultMaxLength ? 1 : 0;
   } catch (const std::exception& error) {
      parser.reset();
      snprintf(result, resultMaxLength, "VFM script evaluation failed: %s", error.what());
      return 1;
   } catch (...) {
      parser.reset();
      snprintf(result, resultMaxLength, "VFM script evaluation failed with an unknown exception");
      return 1;
   }
#endif
}
